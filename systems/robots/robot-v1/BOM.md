# Robot V1 parts inventory and Phoxal library coverage

The mapping follows the two input files without silently treating an unordered electronics shopping list as a complete wired robot. Quantities are **physical parts**.

| Phase | Part | Quantity | Reusable definition / treatment |
| --- | --- | ---: | --- |
| 1 | NVIDIA Orin Nano 8GB Developer Kit | 1 | [jetson-orin-nano](../../../components/computing-and-communications/jetson-orin-nano/component.xml): geometry + virtual Host |
| 1 | Waveshare AX210 Wi-Fi/Bluetooth module | 1 | [waveshare-ax210](../../../components/computing-and-communications/waveshare-ax210/component.xml): passive board |
| 1 | Luxonis OAK-D Lite AF | 1 | [oak-d-lite-af](../../../components/sensing/oak-d-lite-af/component.xml): RGB/depth proxies |
| 1 | BNO085 IMU | 1 | [bno085-imu](../../../components/sensing/bno085-imu/component.xml): six-axis IMU |
| 1 | DDSM115 motor with wheel | 2 | [existing ddsm115](../../../components/motion-and-mechanics/ddsm115/component.xml): velocity and encoder |
| 1 | USB to RS485 adapter | 1 | [waveshare-usb-rs485](../../../components/computing-and-communications/waveshare-usb-rs485/component.xml): passive adapter |
| 1 | Makita 18V 6Ah battery | 1 | [makita-bl1860b](../../../components/power-and-safety/makita-bl1860b/component.xml): 108Wh power source |
| 1 | XT90S anti-spark connector pair | 1 | BOM only; no wire-level circuit |
| 1 | Inline blade fuse holders | 5 | BOM only; no fuse-trip physics |
| 1 | Latching red emergency stop | 1 | [emergency-stop](../../../components/power-and-safety/emergency-stop/component.xml): momentary proxy, **not** safety-certified |
| 1 | INA226 power monitor | 1 | [ina226-power-monitor](../../../components/power-and-safety/ina226-power-monitor/component.xml): physical board, no current API yet |
| 1 | Pololu 5V / 9A D24V90F5 buck | 1 | [pololu-d24v90f5](../../../components/power-and-safety/pololu-d24v90f5/component.xml): passive; not the Jetson power source |
| 1 | Fuse assortment | 1 | BOM only |
| 1 | Electrolytic capacitor assortment | 1 | BOM only |
| 1 | XT90 connectors | 1 pack | BOM only |
| 2 | 20W white IP65 work floodlight | 3 | [worklight-20w](../../../components/lighting-and-indicators/worklight-20w/component.xml): typed Light + Driver |
| 2 | 48-LED infrared illuminator | 1 optional | [ir-illuminator-48](../../../components/lighting-and-indicators/ir-illuminator-48/component.xml): passive, spectral IR not supported |
| 2 | VL53L1X or VL53L5CX ToF (listing ambiguous) | 12 | [vl53l1x](../../../components/sensing/vl53l1x/component.xml): single ray; [vl53l5cx](../../../components/sensing/vl53l5cx/component.xml): 8×8 depth proxy |
| 2 | u-blox ZED-F9P RTK board + antenna | 1 pair | [zed-f9p-rtk](../../../components/sensing/zed-f9p-rtk/component.xml) and [gnss-active-antenna](../../../components/sensing/gnss-active-antenna/component.xml), both passive until GNSS API exists |
| 2 | XL4015 adjustable DC-DC buck | 1 | [xl4015-buck](../../../components/power-and-safety/xl4015-buck/component.xml): passive, no regulator electrical behavior |

The purchase list omits the chassis, rear caster, brackets, GNSS and IR mounting hardware, battery interface, regulated Jetson DC-jack supply and physical safety controller.

**Hardware warnings:** confirm the specific BNO085 breakout, the ToF component choice (the names are not interchangeable), and the exact battery identity. The 220W Makita pack peak in the simulation is assumed. Validate actual battery current and voltage profile, switching regulator, wiring/fuses and a hardware interlock separately.

## Derived System bill of materials

Studio derives its Bill of Materials from the installed Component occurrences in [system.xml](system.xml).
The current concept assembly has 12 part rows and 13 installed units, including two DDSM115s.
The installed rows omit inventory-only items in the table above.
Model materials describe the simulation, including its estimated chassis alloy and tire contacts.
The chassis, rear caster, generic BNO085 breakout, INA226 breakout and emergency-stop proxy have unspecified procurement.

The reusable definitions record the [DDSM115](https://www.waveshare.com/ddsm115.htm), [USB TO RS485 adapter 17286](https://www.waveshare.com/usb-to-rs485.htm), [Wireless-AX210](https://www.waveshare.com/wireless-ax210.htm), [OAK-D Lite AF A00483](https://checkout.luxonis.com/products/oak-d-lite-1?variant=42583102456031), [Makita BL1860B](https://www.makitauk.com/product/bl1860b), [Pololu D24V90F5](https://www.pololu.com/product/2866) and [Jetson Orin Nano Developer Kit](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/hardware_layout.html).
The extra AX210 is an explicit occurrence in the concept model.
NVIDIA's kit documentation also lists an included wireless module, so confirm the intended wireless configuration before treating both rows as separately required purchases.
