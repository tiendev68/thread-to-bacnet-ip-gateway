/*
 * provision_server.c — HTTP provisioning endpoint for the bridge mapping table.
 *
 * GET  /api/map  → JSON array of current map entries
 * POST /api/map  → replace map; body is the same JSON array format used by NVS.
 *
 * Example (curl):
 *   curl http://169.254.1.200/api/map
 *   curl -X POST http://169.254.1.200/api/map \
 *        -H 'Content-Type: application/json' \
 *        -d '[{"eui64":"aabbccddeeff0011","uri":"s/temp","type":"AI","instance":1}]'
 */

#include <stdlib.h>
#include <string.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "bridge.h"
#include "metrics.h"

static const char *TAG = "prov_srv";

#define MAX_BODY_LEN 4096

/* GET /api/map */
static esp_err_t map_get_handler(httpd_req_t *req)
{
    char *json = bridge_get_map_json();
    if (!json) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    esp_err_t ret = httpd_resp_sendstr(req, json);
    free(json);
    return ret;
}

/* POST /api/map */
static esp_err_t map_post_handler(httpd_req_t *req)
{
    int content_len = req->content_len;
    if (content_len <= 0 || content_len > MAX_BODY_LEN) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                            "body must be 1–4096 bytes");
        return ESP_FAIL;
    }

    char *body = malloc(content_len + 1);
    if (!body) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    int received = httpd_req_recv(req, body, content_len);
    if (received <= 0) {
        free(body);
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    body[received] = '\0';

    esp_err_t err = bridge_update_map_from_json(body);
    free(body);

    if (err == ESP_ERR_INVALID_ARG) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                            "invalid JSON — expected array of map entries");
        return ESP_FAIL;
    }
    if (err != ESP_OK) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
}

/* GET /api/metrics */
static esp_err_t metrics_get_handler(httpd_req_t *req)
{
    char *json = metrics_get_json();
    if (!json) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    esp_err_t ret = httpd_resp_sendstr(req, json);
    free(json);
    return ret;
}

static const httpd_uri_t s_get = {
    .uri     = "/api/map",
    .method  = HTTP_GET,
    .handler = map_get_handler,
};

static const httpd_uri_t s_post = {
    .uri     = "/api/map",
    .method  = HTTP_POST,
    .handler = map_post_handler,
};

static const httpd_uri_t s_metrics_get = {
    .uri     = "/api/metrics",
    .method  = HTTP_GET,
    .handler = metrics_get_handler,
};

void provision_server_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 8;
    httpd_handle_t srv = NULL;

    if (httpd_start(&srv, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed");
        return;
    }
    httpd_register_uri_handler(srv, &s_get);
    httpd_register_uri_handler(srv, &s_post);
    httpd_register_uri_handler(srv, &s_metrics_get);
    ESP_LOGI(TAG, "Provisioning server on port %u — GET/POST /api/map, GET /api/metrics",
             cfg.server_port);
}
