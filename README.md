<p align="center">
  <img src="./Renders/banner.png" alt="Nif-T PCB render" width="100%" />
</p>

# Nif-T - An All-in-One Smart-Home Automation Board

### Wired relay control for Home Assistant projects.

Nif-T is an ESP32-based smart-home controller built around eight relay outputs, Ethernet, and Power over Ethernet. It puts the controller, its network connection, and its physical outputs on a single board for automation projects that need to switch real devices.

I created Nif-T partly because I wanted to figure out how ethernet worked  by trying my hand at a practical implementation. Also, since this board has POE, it means that I can have this board working in an area further from any networks and all I need to run to that area is a single Ethernet cable.

> **Where this project is at:** The first board is built, and everything on it works except Ethernet. The design files in this repo now include the Ethernet fixes from [Issue #1](https://github.com/SharKingStudios/Nif-T/issues/1), but the revised board has not been built or tested yet.

## Renders

<p align="center">
  <img src="./Renders/topPCBRender.png" alt="Top PCB render" width="100%" />
  <img src="./Renders/bottomPCBRender.png" alt="Bottom PCB render" width="100%" />
  <img src="./Renders/sidePCBRender.png" alt="Side PCB render" width="100%" />
</p>

## Hardware Specifications

| Specification | Details |
| :--- | :--- |
| Microcontroller | ESP32-WROOM-32E-N8 |
| Network interface | LAN8720A Ethernet PHY with an RJ45 connector with integrated magnetics |
| Power | IEEE 802.3af PoE and onboard power regulation |
| Outputs | Eight Omron G5NB 5 V relay channels with terminal-block connections |
| Status and input | Ten SK6812 RGB LEDs, a piezo buzzer, and a user button |
| Programming | USB-C connector with CH340C USB-to-UART bridge |
| PCB | 100 x 100 mm, four copper layers |

The complete bill of materials is available in [BOM.csv](./BOM.csv).

## Firmware

[`Firmware/Nif-T_firmware/`](./Firmware/Nif-T_firmware/) is an Arduino sketch for MQTT control over Ethernet. It publishes Home Assistant MQTT discovery data for the relay outputs and the RGBW LED group.

[`Firmware/NifTwebserver/`](./Firmware/NifTwebserver/) is a separate Arduino web-server implementation for testing the board, configured for Wi-Fi by default. It provides local relay, LED, buzzer, and pin control through a browser interface.

The board assigns GPIO16 to both relay 8 and the buzzer. Each firmware option must select which function owns that shared pin.

## Testing & Results

The first board was assembled and tested. Its features work as intended except for Ethernet, which does not work.

A schematic review in [Issue #1](https://github.com/SharKingStudios/Nif-T/issues/1) (thanks to [jadam3k](https://github.com/jadam3k)) and a follow-up check against the LAN8720A datasheet found several faults. The current schematic, PCB, and Gerbers include these needed changes.

## Contributing

Ideas, improvements, design reviews, and constructive roasting are welcome.

Feel free to open an issue or submit a pull request. Feedback on the hardware, firmware, and overall design is appreciated, especially if you've spotted something I've overlooked.

## Disclaimer

Nif-T is an experimental, open-source hardware project, not a commercially validated automation controller. It has been assembled and tested, but its reliability, electrical limits, and long-term operating behavior have yet to be evaluated.

Working with relay-controlled loads, PoE power, and mains-connected equipment carries inherent risks. Use appropriate safety precautions when assembling, powering, or testing this hardware.

If you wire mains incorrectly or let the magic smoke out, that's on you.

## License

This project is released under the [MIT License](./LICENSE).
