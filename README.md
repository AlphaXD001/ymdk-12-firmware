# YMD012

Replacement firmware for the YMDK-style 12-key pad with three knobs (Geehy APM32F103CBT6, UF2 bootloader). The stock application never enumerated as a keyboard on some Windows 11 PCs. This one enumerates as a normal keyboard and can be configured in [Vial](https://get.vial.today) and [VIA](https://usevia.app).

USB identity while this firmware is running:

- Vendor `0x1209`
- Product `0xD012`
- Product name `YMD012`

`0x1209` / `0xD012` is a test identity so the pad can be told apart from the stock board. It is not a registered [pid.codes](https://pid.codes) assignment.

## Flash

1. Put the pad into its bootloader. A drive named `MT.KEY` appears.
2. Copy `YMD012.uf2` onto that drive.
3. The drive ejects itself. The pad types `hi` once when it connects.

The file starts at `0x08004000`. The bootloader skips anything below that, so this does not replace the bootloader. Use the Vial build from <https://get.vial.today>.

## Vial

The picture is stored on the keyboard. After this UF2 is flashed, each knob is three keys sitting together:

- the left key is counter-clockwise (turn left)
- the right key is clockwise (turn right)
- the key beside that pair is the click

There is no control that switches a knob from counter-clockwise to clockwise. Both directions are on the keymap. If a previous firmware only draws one key per knob, choose **File → Sideload VIA JSON** and open `YMD012-vial.json`.

## VIA

VIA's public keyboard list does not contain this ID, and this firmware reports VIA protocol 9, which asks for a V2 definition. The **Use V2 definitions** switch has to be on. That is the deprecated path, and it is the one this pad matches.

1. Settings → turn on **Show Design tab**.
2. Design tab → turn on **Use V2 definitions**.
3. Load `YMD012-via.json`.
4. Configure → authorize `YMD012`.

`Fetching v2 definition failed` for YMD012 `0x1209` / `0xD012` means the public list returned nothing. It can still print after the file is loaded. The Configure tab is the part that matters.

Click a knob to set **Rotate Counterclockwise**, **Rotate Clockwise**, and **Press**. Those three only work on this UF2. Older builds answer the knob request with "unsupported" and VIA shows an error instead of the menu.

## Limits

- Remaps live in RAM. Unplugging the pad restores the test keymap.
- Media keys such as volume can be assigned. This firmware has no consumer-control report, so they do not change system volume.
- **Security → Reboot to bootloader** does not enter the bootloader. Use the pad's own bootloader method.

## Source

`firmware/main.c` is the whole application: freestanding C, Cortex-M3, linked at `0x08004000`. `firmware/vial_def.inc` is the LZMA copy of `YMD012-vial.json`.

```
arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -Os -ffreestanding -nostdlib -nostartfiles -fno-builtin -Wall -Wextra -Werror -Wl,-Map=firmware.map -T linker.ld -o firmware.elf main.c
arm-none-eabi-objcopy -O binary firmware.elf firmware.bin
```

The UF2 is a standard UF2 with no family ID, 256-byte payload, first block at `0x08004000`.
