/*
 * bacnet_port.c — BACnet/IP platform port for ESP-IDF
 *
 * Replaces ports/linux/bip-init.c from bacnet-stack v1.3.8.
 *
 * In bacnet-stack v1.3.x there is NO src/bacnet/datalink/bip.c.
 * The entire BIP layer lives in the port file:
 *   - This file provides ALL functions declared in bacnet/datalink/bip.h.
 *   - bvlc_handler() and bvlc_send_pdu() come from bacnet/basic/bbmd/h_bbmd.c.
 *   - datalink.h maps datalink_* macros directly to bip_* (no datalink.c needed).
 *
 * Address byte-order conventions (matching ports/linux/bip-init.c):
 *   - s_ip_nbo / s_bcast_nbo : IPv4 in network byte order (as lwIP delivers it)
 *   - s_port_nbo              : UDP port in network byte order (for socket + mac)
 *   - BACNET_IP_ADDRESS.port  : host byte order when passed to bvlc_handler /
 *                               used as send destination (bvlc layer convention)
 */
#include <string.h>
#include <errno.h>
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "esp_netif.h"
#include "esp_log.h"

#include "bacnet/datalink/bip.h"          /* our own declarations */
#include "bacnet/basic/bbmd/h_bbmd.h"     /* bvlc_handler, bvlc_send_pdu */
#include "bacnet/datalink/bvlc.h"         /* BVLL_TYPE_BACNET_IP */
#include "bacnet/bacdef.h"

#include "bridge.h"   /* bacnet_bip_set_active_netif, bacnet_bip_reinit_on_failover */

static const char *TAG = "bacnet_bip";

/* ---- private state (mirrors linux port's BIP_Socket / BIP_Address etc.) -- */

static int          s_sock         = -1;
static esp_netif_t *s_active_netif = NULL;
static bool         s_debug        = false;

/* Port and IP addresses — all in network byte order.
 * Port default 0xBAC0 (47808): htons(0xBAC0) on little-endian ESP32 = 0xC0BA. */
static uint16_t s_port_nbo  = 0;   /* set in bip_set_port(), used for socket + mac */
static uint32_t s_ip_nbo    = 0;   /* device IPv4, NBO, 4 bytes */
static uint32_t s_bcast_nbo = 0;   /* broadcast IPv4, NBO, 4 bytes */
static bool     s_port_changed = false;

/* ---- ESP32-specific helpers (called by net_mgr / bacnet_task) ------------ */

void bacnet_bip_set_active_netif(esp_netif_t *netif)
{
    s_active_netif = netif;
}

/* Read IP + netmask from s_active_netif and update s_ip_nbo / s_bcast_nbo. */
static bool refresh_addresses(void)
{
    esp_netif_ip_info_t ip;
    if (!s_active_netif ||
        esp_netif_get_ip_info(s_active_netif, &ip) != ESP_OK ||
        ip.ip.addr == 0) {
        ESP_LOGW(TAG, "no active netif / no IP — cannot init BIP");
        return false;
    }
    s_ip_nbo    = ip.ip.addr;
    s_bcast_nbo = s_ip_nbo | (~ip.netmask.addr);   /* directed broadcast, NBO */

    if (s_debug) {
        ESP_LOGI(TAG, "BIP addr=" IPSTR " bcast=%u.%u.%u.%u",
                 IP2STR(&ip.ip),
                 (s_bcast_nbo)       & 0xFF, (s_bcast_nbo >> 8)  & 0xFF,
                 (s_bcast_nbo >> 16) & 0xFF, (s_bcast_nbo >> 24) & 0xFF);
    }
    return true;
}

/* =========================================================================
 * Functions required by bacnet/datalink/bip.h  (bip_init, bip_cleanup, …)
 * ========================================================================= */

/* note: define init, set_interface, and cleanup in your port */
bool bip_init(char *ifname)
{
    (void)ifname;
    if (s_port_nbo == 0) {
        bip_set_port(0xBAC0);   /* default BACnet/IP port */
    }
    if (!refresh_addresses()) return false;

    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_sock < 0) {
        ESP_LOGE(TAG, "socket() failed: %d", errno);
        return false;
    }

    int on = 1;
    /* CONFIG_LWIP_SO_REUSE must be y in sdkconfig.defaults */
    setsockopt(s_sock, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    setsockopt(s_sock, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));

    struct sockaddr_in sa = {
        .sin_family      = AF_INET,
        .sin_addr.s_addr = htonl(INADDR_ANY),
        .sin_port        = s_port_nbo,   /* already in NBO */
    };
    if (bind(s_sock, (struct sockaddr *)&sa, sizeof(sa)) < 0) {
        ESP_LOGE(TAG, "bind() failed: %d", errno);
        close(s_sock);
        s_sock = -1;
        return false;
    }

    ESP_LOGI(TAG, "BACnet/IP up on UDP %u", ntohs(s_port_nbo));
    return true;
}

void bip_set_interface(char *ifname)
{
    (void)ifname;
}

void bip_cleanup(void)
{
    if (s_sock >= 0) {
        close(s_sock);
        s_sock = -1;
    }
}

bool bip_valid(void)
{
    return s_sock >= 0;
}

int bip_get_socket(void)
{
    return s_sock;
}

int bip_get_broadcast_socket(void)
{
    return s_sock;   /* single socket handles both unicast + broadcast */
}

/* ---- Port number -------------------------------------------------------- */

void bip_set_port(uint16_t port)
{
    if (ntohs(s_port_nbo) != port) {
        s_port_changed = true;
        s_port_nbo = htons(port);
    }
}

uint16_t bip_get_port(void)
{
    return ntohs(s_port_nbo);
}

bool bip_port_changed(void)
{
    bool changed = s_port_changed;
    s_port_changed = false;
    return changed;
}

/* ---- Address setters/getters ------------------------------------------- */

bool bip_set_addr(BACNET_IP_ADDRESS *addr)
{
    if (!addr) return false;
    memcpy(&s_ip_nbo, addr->address, 4);
    /* addr->port is in host byte order (bvlc convention); convert to NBO */
    s_port_nbo = htons(addr->port);
    return true;
}

bool bip_get_addr(BACNET_IP_ADDRESS *addr)
{
    if (!addr) return false;
    memcpy(addr->address, &s_ip_nbo, 4);
    addr->port = ntohs(s_port_nbo);   /* return host byte order */
    return true;
}

bool bip_set_broadcast_addr(BACNET_IP_ADDRESS *addr)
{
    if (!addr) return false;
    memcpy(&s_bcast_nbo, addr->address, 4);
    return true;
}

bool bip_get_broadcast_addr(BACNET_IP_ADDRESS *addr)
{
    if (!addr) return false;
    memcpy(addr->address, &s_bcast_nbo, 4);
    addr->port = ntohs(s_port_nbo);
    return true;
}

/* ---- Subnet prefix (unused stub) --------------------------------------- */

bool bip_set_subnet_prefix(uint8_t prefix)
{
    (void)prefix;
    return false;
}

uint8_t bip_get_subnet_prefix(void)
{
    return 0;
}

/* ---- Full BACnet address (BACNET_ADDRESS format) ----------------------- */

void bip_get_my_address(BACNET_ADDRESS *my_address)
{
    int i;
    if (!my_address) return;
    my_address->mac_len = 6;
    memcpy(&my_address->mac[0], &s_ip_nbo,   4);   /* IP  — network byte order */
    memcpy(&my_address->mac[4], &s_port_nbo, 2);   /* port — network byte order */
    my_address->net = 0;   /* local only */
    my_address->len = 0;
    for (i = 0; i < MAX_MAC_LEN; i++) my_address->adr[i] = 0;
}

void bip_get_broadcast_address(BACNET_ADDRESS *dest)
{
    int i;
    if (!dest) return;
    dest->mac_len = 6;
    memcpy(&dest->mac[0], &s_bcast_nbo, 4);   /* broadcast IP — NBO */
    memcpy(&dest->mac[4], &s_port_nbo,  2);   /* port — NBO */
    dest->net = BACNET_BROADCAST_NETWORK;
    dest->len = 0;
    for (i = 0; i < MAX_MAC_LEN; i++) dest->adr[i] = 0;
}

/* ---- Debug -------------------------------------------------------------- */

void bip_debug_enable(void)  { s_debug = true; }
void bip_debug_disable(void) { s_debug = false; }

/* ---- Broadcast binding (no-op for direct IP, used for BBMD) ----------- */

int bip_set_broadcast_binding(const char *ip4_broadcast)
{
    (void)ip4_broadcast;
    return 0;
}

/* ---- bip_get_addr_by_name ---------------------------------------------- */

bool bip_get_addr_by_name(const char *host_name, BACNET_IP_ADDRESS *addr)
{
    (void)host_name;
    (void)addr;
    return false;
}

/* =========================================================================
 * bip_send_mpdu — raw UDP send, called by bvlc_send_pdu() after BVLC encode
 *
 * dest->address : IPv4 in network byte order
 * dest->port    : UDP port in HOST byte order  (bvlc convention)
 * ========================================================================= */
int bip_send_mpdu(BACNET_IP_ADDRESS *dest, uint8_t *mtu, uint16_t mtu_len)
{
    if (s_sock < 0) return 0;

    struct sockaddr_in to = {
        .sin_family = AF_INET,
        .sin_port   = htons(dest->port),   /* dest->port is HBO → convert to NBO */
    };
    memcpy(&to.sin_addr.s_addr, dest->address, 4);   /* IP already NBO */

    int n = sendto(s_sock, mtu, mtu_len, 0, (struct sockaddr *)&to, sizeof(to));
    if (n < 0 && s_debug) {
        ESP_LOGW(TAG, "sendto failed: %d", errno);
    }
    return (n < 0) ? 0 : n;
}

/* =========================================================================
 * bip_send_pdu — called by the APDU/NPDU layer; delegates BVLC framing
 *                to bvlc_send_pdu() in bacnet/basic/bbmd/h_bbmd.c
 * ========================================================================= */
int bip_send_pdu(BACNET_ADDRESS *dest,
                 BACNET_NPDU_DATA *npdu_data,
                 uint8_t *pdu, unsigned pdu_len)
{
    return bvlc_send_pdu(dest, npdu_data, pdu, pdu_len);
}

/* =========================================================================
 * bip_receive — called by datalink_receive() macro (BACDL_BIP maps to this)
 *
 * Receives one full BVLC packet into 'pdu', strips the BVLC header using
 * bvlc_handler(), then shifts the NPDU down to pdu[0].
 * Returns the NPDU length, or 0 on timeout / error / non-BACnet packet.
 * ========================================================================= */
uint16_t bip_receive(BACNET_ADDRESS *src,
                     uint8_t *pdu, uint16_t max_pdu, unsigned timeout)
{
    if (s_sock < 0) return 0;

    fd_set read_fds;
    FD_ZERO(&read_fds);
    FD_SET(s_sock, &read_fds);
    struct timeval tv = {
        .tv_sec  = timeout / 1000,
        .tv_usec = (timeout % 1000) * 1000,
    };
    if (select(s_sock + 1, &read_fds, NULL, NULL, &tv) <= 0) return 0;

    struct sockaddr_in sin = { 0 };
    socklen_t sin_len = sizeof(sin);
    int received = recvfrom(s_sock, (char *)pdu, max_pdu, 0,
                            (struct sockaddr *)&sin, &sin_len);
    if (received <= 0) return 0;

    /* Quick sanity: first byte must be BVLC type for BACnet/IP */
    if (pdu[0] != BVLL_TYPE_BACNET_IP) return 0;

    /* Build BACNET_IP_ADDRESS from sender (port in host byte order) */
    BACNET_IP_ADDRESS addr = { 0 };
    memcpy(addr.address, &sin.sin_addr.s_addr, 4);   /* NBO */
    addr.port = ntohs(sin.sin_port);                  /* HBO — bvlc convention */

    /* bvlc_handler() returns the BVLC header offset; NPDU follows at pdu[offset] */
    int offset = bvlc_handler(&addr, src, pdu, (uint16_t)received);
    if (offset <= 0) return 0;

    uint16_t npdu_len = (uint16_t)(received - offset);
    if (npdu_len > max_pdu) return 0;

    /* Shift NPDU to front of buffer (linux port does this with a loop) */
    memmove(pdu, pdu + offset, npdu_len);

    return npdu_len;
}

/* =========================================================================
 * bacnet_bip_reinit_on_failover — called by bacnet_task when net_mgr signals
 * an Ethernet ↔ Wi-Fi failover.  Re-creates the socket on the new interface.
 * The broadcast address changes on failover so a full bip_init is required.
 * ========================================================================= */
bool bacnet_bip_reinit_on_failover(esp_netif_t *new_netif)
{
    bip_cleanup();
    bacnet_bip_set_active_netif(new_netif);
    bool ok = bip_init(NULL);
    if (!ok) ESP_LOGE(TAG, "BIP reinit failed after failover");
    return ok;
}
