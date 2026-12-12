# Thread-to-BACnet/IP Gateway

An embedded gateway designed to integrate Thread-based IoT devices into existing Building Management Systems (BMS) using BACnet/IP.

The project combines custom PCB hardware and embedded firmware to enable bidirectional data exchange between Thread devices and BACnet/IP networks.

## Project Overview

The gateway provides a communication bridge between two protocols commonly used in different parts of building automation systems:

- **Thread:** A low-power IPv6-based mesh networking protocol for IoT devices.
- **BACnet/IP:** A building automation communication protocol used by BMS controllers and monitoring systems.
- **CoAP:** The application-layer protocol used for communication between the gateway and Thread devices.

The system receives sensor data from Thread devices, maps it to BACnet objects, and forwards BACnet control commands to Thread-based actuators.

### Key Features

- Bidirectional Thread-to-BACnet/IP communication.
- OpenThread Host–RCP architecture using ESP32-S3 and ESP32-H2.
- CoAP communication for sensor data and actuator control.
- Automatic Thread device discovery using CoRE Link Format (`/.well-known/core`).
- Dynamic mapping between CoAP resources and BACnet objects.
- BACnet/IP communication over Ethernet and Wi-Fi.
- Automatic Ethernet/Wi-Fi network failover.
- Persistent device mapping using NVS.
- Firmware update support for the ESP32-H2 RCP from the ESP32-S3.

## System Architecture

The system consists of three main firmware projects:

| Module              | Hardware | Responsibility                                                             |
|---                  |---       |---                                                                         |
| Gateway Application | ESP32-S3 | OpenThread Host, CoAP, BACnet/IP, network management and protocol bridging |
| Thread RCP          | ESP32-H2 | IEEE 802.15.4 radio and MAC operations                                     |
| Thread End Device   | ESP32-H2 | Simulated Thread sensor and actuator device for testing                    |

The ESP32-S3 and ESP32-H2 communicate through UART using the Spinel protocol with hardware RTS/CTS flow control.

### Data Flow

**Thread to BACnet/IP — Sensor Data**

1. A Thread End Device sends sensor data using CoAP POST.
2. The ESP32-S3 receives and processes the CoAP message.
3. The bridge maps the received resource to the corresponding BACnet object.
4. The BACnet object value is updated and becomes available to the BMS.

![Sensor Data Flow](docs/images/architecture/sensor_flow.png)

**BACnet/IP to Thread — Actuator Control**

1. A BACnet client sends a WriteProperty request.
2. The gateway identifies the mapped Thread device and CoAP resource.
3. A CoAP PUT request is sent to the corresponding End Device.
4. The End Device processes the command and updates its actuator state.

![Actuator Data Flow](docs/images/architecture/actuator_flow.png)

## Hardware Design

The gateway hardware is implemented on a custom four-layer PCB designed using KiCad.

### Main Hardware Components

| Component          | Function                      |
|---                 |---                            |
| ESP32-S3           | Main application processor    |
| ESP32-H2           | Thread Radio Co-Processor     |
| W5500              | Ethernet controller           |
| 24V DC power input | Main power supply             |
| Wi-Fi antenna      | Wireless network connectivity |
| Thread antenna     | IEEE 802.15.4 connectivity    |

### PCB Design

The PCB integrates the processing, wireless communication, Ethernet and power supply circuits into a single board.

![Hardware Overview](docs/images/hardware/hardware_overview.png)

**PCB Layout and Assembly**

![PCB Component Placement](docs/images/hardware/pcb_component_placement.png)

| PCB View | Image |
|---|---|
| Front | ![PCB Front](docs/images/hardware/pcb_front.jpg) |
| Back | ![PCB Back](docs/images/hardware/pcb_back.jpg) |

The KiCad project files and manufacturing outputs are available in the [`HARDWARE/`](HARDWARE/) directory.

## Firmware Architecture

The firmware is developed using **ESP-IDF v5.5.4** and **FreeRTOS**.

### Software Stack

| Layer                        | Technology       |
|---                           |---               |
| Operating System             | FreeRTOS         |
| Development Framework        | ESP-IDF v5.5.4   |
| Thread Networking            | OpenThread       |
| RCP Communication            | Spinel over UART |
| Application Protocol         | CoAP             |
| Building Automation Protocol | BACnet/IP        |
| Ethernet                     | W5500            |
| Persistent Storage           | NVS              |
| PCB Design                   | KiCad            |

### Main Firmware Responsibilities

**ESP32-S3 – Gateway Application**

- Initializes and manages the OpenThread Host stack.
- Communicates with ESP32-H2 through Spinel UART.
- Handles CoAP communication with Thread devices.
- Integrates the BACnet/IP stack.
- Converts CoAP resources into BACnet objects and vice versa.
- Manages Ethernet/Wi-Fi connectivity and network failover.
- Stores device mappings and configuration in NVS.

**ESP32-H2 – Thread RCP**

- Handles IEEE 802.15.4 radio operations.
- Communicates with the ESP32-S3 through UART and Spinel.
- Runs the RCP firmware independently of the gateway application logic.

**Thread End Device**

- Simulates temperature and motion sensor resources.
- Provides relay and fan actuator resources.
- Supports CoAP communication with the gateway.

### CoAP Resource Mapping

| CoAP Resource       | Method | Data Type   | BACnet Object    |
|---                  |---     |---          |---               |
| `/s/temp`           | POST   | Float32     | Analog Input     |
| `/s/motion`         | POST   | Boolean     | Binary Input     |
| `/a/relay`          | PUT    | Boolean     | Binary Output    |
| `/a/fan`            | PUT    | Float32     | Analog Output    |
| `/.well-known/core` | GET    | Link Format | Device Discovery |

### BACnet/IP Objects

The gateway implements four main BACnet object types:

- Analog Input (AI)
- Binary Input (BI)
- Analog Output (AO)
- Binary Output (BO)

Supported BACnet services include device/object discovery, ReadProperty, ReadPropertyMultiple and WriteProperty.

## Testing and Results

The system was tested using a custom Thread End Device and a BACnet client.

### Test Setup

![Test Setup](docs/images/testing/test_setup.jpg)

### Performance Results

| Test                                         | Result              |
|---                                           |---                  |
| Thread-to-BACnet internal processing latency | 6.267 ms average    |
| BACnet-to-Thread round-trip latency          | 29 ms average       |
| Thread End Device re-join time               | Approximately 0.5 s |
| Ethernet-to-Wi-Fi failover                   | 16.85 s average     |
| Wi-Fi-to-Ethernet recovery                   | 32.4 s average      |
| Free heap after boot                         | 22,099 bytes        |
| `bacnet_task` stack margin                   | 2,064 bytes         |

**Important measurement note:** The 6.267 ms Thread-to-BACnet result measures internal gateway processing after the CoAP POST has already reached the gateway. It does not include the Thread radio transmission time.

### Reliability Testing

- CoAP communication was tested in both directions.
- The reported final application-message loss rate was 0% after retransmissions under the test conditions.
- A 30-minute continuous operation test recorded no Thread detach events on the simulated End Device.
- Ethernet/Wi-Fi failover and network recovery were evaluated.

These results represent the specific hardware and test conditions used in this project. They should not be interpreted as guarantees for all network environments.

## Repository Structure

```text
thread_bacnet_gateway/
│
├── README.md
│
├── docs/
│   ├── hardware/
│   │   └── Hardware design documentation
│   │
│   ├── image/
│   │   ├── architecture/
│   │   ├── hardware/
│   │   └── testing/
│   │
│   └── test_results/
│       └── Testing and evaluation documentation
│
├── HARDWARE/
│   ├── KiCad project files
│   ├── Schematic
│   ├── PCB layout
│   ├── BOM
│   └── Production files
│
├── gateway_app/
│   └── ESP32-S3 Gateway firmware
│
├── ot_rcp/
│   └── ESP32-H2 RCP firmware
│
├── end_device/
│   └── Thread End Device firmware
│
├── h2_prog_helper/
│   └── ESP32-H2 programming helper
│
├── tools/
└── BACNET_PORTING.md
```

## Build and Installation

### Requirements

- ESP-IDF v5.5.4
- ESP32-S3 development board or custom gateway PCB
- ESP32-H2 RCP hardware
- Thread End Device hardware
- KiCad (for hardware design files)

### Firmware Projects

Each firmware project is built and flashed independently using ESP-IDF.

**1. Gateway Application – ESP32-S3**

```bash
cd gateway_app
idf.py set-target esp32s3
idf.py menuconfig
idf.py build
idf.py flash monitor
```

**2. Thread RCP – ESP32-H2**

```bash
cd ot_rcp
idf.py set-target esp32h2
idf.py menuconfig
idf.py build
idf.py flash monitor
```

**3. Thread End Device – ESP32-H2**

```bash
cd end_device
idf.py set-target esp32h2
idf.py menuconfig
idf.py build
idf.py flash monitor
```

### Configuration Notes

Before building, configure the required hardware settings and Thread network parameters for your own devices.

- Configure the Thread Active Dataset consistently between the gateway and End Device.
- Configure network credentials locally.
- Check UART pins, baud rate and hardware flow control.
- Verify Ethernet and Wi-Fi settings for your network.
- Do not commit real Thread Network Keys, PSKc values, Wi-Fi passwords or private configuration files.

Refer to the individual project directories for project-specific configuration.

## Documentation

Additional technical documents and project evidence are available in the `docs/` directory:

- Hardware requirements and design decisions.
- Hardware schematic and PCB design documentation.
- System architecture and communication flow diagrams.
- Testing procedures and evaluation results.

The original KiCad design files are available in `hardware/`.

## Limitations and Future Improvements

The current implementation has several limitations that define the scope for future development:

- The gateway operates as an OpenThread FTD and terminates CoAP at the application layer. It is not a complete Thread Border Router and does not implement NAT64 or DNS64.
- Testing was performed using a custom simulated Thread End Device rather than commercial third-party Thread devices.
- Thread commissioning currently relies on manually configured Active Dataset parameters.
- Ethernet/Wi-Fi failover and recovery times can be improved.
- Actuator command acknowledgement and physical state synchronization can be made more robust.
- A dedicated monitoring interface could improve system observability.

## Author

Designed and implemented as an embedded systems graduation project, covering both firmware development and PCB hardware design.

**Focus Areas:** Embedded C, ESP-IDF, FreeRTOS, OpenThread, CoAP, BACnet/IP, UART/Spinel, Ethernet, KiCad and PCB Design.
