# STM32 GNU Arm build

Install GNU Arm Embedded GCC (including newlib-nano) and GNU Make. From this
directory run

```sh
make -f Makefile.gcc -j4
```

The flash image is `build/gcc/Robocon.hex`. The ELF and raw binary are
`build/gcc/Robocon.elf` and `build/gcc/Robocon.bin`. The binary starts at
flash address `0x08000000`. Use STM32CubeProgrammer with the board's ST-LINK
connection to program the HEX, then verify the download.

To rebuild from scratch run `make -f Makefile.gcc clean` followed by the
build command. The Makefile expects a recent GNU linker with READONLY output
section support.

For the MiniPC mission setup see
`../../RoboconminiPC/Documentation/EARTH_MISSION.md`. The mission remains
disabled until its calibration has been completed.
