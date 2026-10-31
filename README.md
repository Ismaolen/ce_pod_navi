# CE-POD Navigation

This project contains two STM32 firmware applications and Raspberry Pi data-capture scripts for synchronized in-place rotation and VL53L5CX Time-of-Flight (ToF) acquisition on the CE-POD platform. The motor firmware controls the three-motor drive and provides rotation and synchronization data, while the ToF firmware acquires sensor frames with angle information. The Raspberry Pi scripts receive the USB data streams and write binary capture files.

<p align="center">
  <img src="docs/media/ce_pod_navi_github_hq.gif" alt="CE-POD rotating in place between two reference objects" width="640">
</p>

## Project parts

- **`cepod-stm-motor`** — STM32G431 motor firmware. It controls the three motors using encoder feedback, performs repeated 360° in-place rotations, reads the battery voltage, generates synchronization and encoder-simulation outputs, and sends binary rotation/status data over USB CDC.
- **`cepod-stm-tof`** — STM32G474 ToF firmware. It initializes and reads the VL53L5CX over I2C, reacts to the synchronization input, uses encoder counts to track angular progress, and sends ToF frames and synchronization packets over USB CDC.
- **`read_data`** — Raspberry Pi Python scripts for receiving the motor and ToF USB streams and writing binary capture files with host timestamps. `motor_rx.py` can also send the requested test-round count to the motor firmware.

## Structure

```text
ce_pod_navi/
├── cepod-stm-motor/
│   ├── cepod-stm-motor.ioc
│   ├── CMakeLists.txt
│   ├── Core/
│   │   ├── Src/main.c
│   │   ├── Inc/ce_pod.h
│   │   ├── Src/ce_pod.c
│   │   ├── Inc/conf/config.h
│   │   ├── Inc/conf/config.c
│   │   ├── Inc/rotation/Inc/rotate_in_place.h
│   │   ├── Inc/rotation/Src/rotate_in_place.c
│   │   ├── Inc/rotation/Inc/usb_ring.h
│   │   ├── Inc/rotation/Src/usb_ring.c
│   │   ├── Inc/sync_out.h
│   │   └── Src/sync_out.c
│   └── USB_Device/App/usbd_cdc_if.c
├── cepod-stm-tof/
│   ├── cepod-stm-tof.ioc
│   ├── CMakeLists.txt
│   ├── Core/
│   │   ├── Src/main.c
│   │   ├── app/Inc/sensor_min.h
│   │   ├── app/Src/sensor_min.c
│   │   ├── app/Inc/usb_ring.h
│   │   ├── app/Src/usb_ring.c
│   │   ├── app/Inc/debug_helper.h
│   │   ├── app/Src/debug_helper.c
│   │   ├── Inc/User/platform.h
│   │   └── Src/User/platform.c
│   └── USB_Device/App/usbd_cdc_if.c
└── read_data/
    └── raspi/
        ├── motor/motor_rx.py
        └── tof/tof_rx.py
```

The `.ioc` files contain the STM32CubeMX hardware configuration. The `Core` files contain the project-specific firmware logic, and `USB_Device/App/usbd_cdc_if.c` provides the USB CDC interface used by each firmware application.


## License

The original code developed for this project is licensed under the [BSD 3-Clause License](LICENSE.md).

Third-party software components, including STMicroelectronics libraries and CMSIS, remain subject to their respective license terms. The corresponding license files are provided within their component directories.
