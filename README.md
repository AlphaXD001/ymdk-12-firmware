# YMD012

Replacement firmware for the YMDK-style 12-key pad with three knobs (Geehy APM32F103CBT6, UF2 bootloader). The stock application never enumerated as a keyboard on some Windows 11 PCs. This one enumerates as a normal keyboard and can be configured in [Vial](https://get.vial.today) and [VIA](https://usevia.app).

USB identity while this firmware is running:

- Vendor `0x1209`
- Product `0xD012`
- Product name `YMD012`
- `bcdDevice` `0x0101`
- Three interfaces: boot keyboard, 32-byte Vial HID, and a 2-byte consumer-control report
- 100 mA

`0x1209` / `0xD012` is a test identity so the pad can be told apart from the stock board. It is not a registered [pid.codes](https://pid.codes) assignment.

## Flash

1. Put the pad into its bootloader. A drive named `MT.KEY` appears.
2. Copy `YMD012.uf2` onto that drive.
3. The drive ejects itself. Unplug and plug the pad back in without the flash button.

On connect it types `hi` once. The lights then show full red, full green, full blue, and stay red. Turns and key presses are ignored until that cycle finishes.

The file starts at `0x08004000`. The bootloader skips anything below that, so this does not replace the bootloader. Use the Vial build from <https://get.vial.today>.

## Default keys

USB points at the top of the switch side. Left means counter-clockwise.

```
[big knob]  CCW i    CW o     click t
[top right] CCW k    CW l     click b
[bottom]    CCW m    CW p     click v

e d c
w s x
q a z
```

## Vial

The picture is stored on the keyboard. After this UF2 is flashed, each knob is three keys sitting together:

- the left key is counter-clockwise (turn left)
- the right key is clockwise (turn right)
- the key beside that pair is the click

There is no control that switches a knob from counter-clockwise to clockwise. Both directions are on the keymap. If a previous firmware only draws one key per knob, choose **File → Sideload VIA JSON** and open `YMD012-vial.json`.

Only layer 0 runs. Layers 1–3 are stored and shown in Vial, and they are not scanned.

A flash or unplug clears every assignment. Bind the keys again after each flash.

### Volume

Volume +, volume −, and mute are consumer-control keys. Assign them from Vial's App, Media and Mouse section. A dial turn taps the usage. Holding a switch holds it.

### Macros

Vial shows M0–M15 and a 512-byte buffer.

1. Add the text with **Add Action**. The memory counter updates from the editor before anything is stored.
2. Click **Save** at the bottom right of the Macros tab. That is the write to the pad.
3. Assign that M-key on the keymap.

**Open Text Editor** expects JSON, such as `[["text","Hola Amigo"]]`. A plain sentence is a JSON error. Add Action is the path that stores a sentence.

M0 starts as the letters `ok`, so playback can be tried before Save. An empty slot types `?`. Both disappear when that slot is saved, and both are lost on unplug.

### Lights

The 16 addressable LEDs are on PB9. Vial's definition has no Lighting tab. Assign the lighting keys from the keycode list. They are handled on the pad. They are not a HID report, so they do not change the monitor brightness.

This Vial build sends the older keycodes. Hue + is `0x5CC5`, Hue − `0x5CC6`, Sat + `0x5CC7`, Sat − `0x5CC8`, Bright + `0x5CC9`, Bright − `0x5CCA`, and M0 is `0x5F12`. The firmware also accepts the newer `0x78xx` lighting codes and `0x7700` macros.

From the steady red at the end of the color cycle:

- Hue + turns the pad green. Hue − turns it blue. Another step continues around the wheel.
- Sat − washes the color toward white. Sat + is already at full until it has been lowered.
- Bright − dims the pad. Bright + is already at full until it has been lowered. Bright − from the bottom turns the LEDs off.
- RGB Toggle turns them off or back on.
- Effect + and Effect − step through solid, rainbow, red/green, and white. In this Vial those two keys are the speed keys. Here they change the pattern, because a speed change on a solid color is invisible.

## VIA

VIA's public keyboard list does not contain this ID, and this firmware reports VIA protocol 9, which asks for a V2 definition. The **Use V2 definitions** switch has to be on. That is the deprecated path, and it is the one this pad matches.

1. Settings → turn on **Show Design tab**.
2. Design tab → turn on **Use V2 definitions**.
3. Load `YMD012-via.json`.
4. Configure → authorize `YMD012`.

`Fetching v2 definition failed` for YMD012 `0x1209` / `0xD012` means the public list returned nothing. It can still print after the file is loaded. The Configure tab is the part that matters.

Click a knob to set **Rotate Counterclockwise**, **Rotate Clockwise**, and **Press**. Those three only work on this UF2. Older builds answer the knob request with "unsupported" and VIA shows an error instead of the menu.

## Limits

- The keymap and macros live in RAM. Unplugging or flashing restores the default letters, the `ok` in M0, and the red lights.
- **Security → Reboot to bootloader** does not enter the bootloader. Use the pad's own bootloader method.
- Mouse keycodes are not sent.

## Source

`firmware/main.c` is the whole application: freestanding C, Cortex-M3, linked at `0x08004000`. `firmware/vial_def.inc` is the LZMA copy of `YMD012-vial.json`. The crystal is 16 MHz. The clock is HSE/2 × 9 = 72 MHz, and USB is 48 MHz.

```
arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -Os -ffreestanding -nostdlib -nostartfiles -fno-builtin -Wall -Wextra -Werror -Wl,-Map=firmware.map -T linker.ld -o firmware.elf main.c
arm-none-eabi-objcopy -O binary firmware.elf firmware.bin
```

The UF2 is a standard UF2 with no family ID, 256-byte payload, first block at `0x08004000`. `YMD012.uf2` in this tree is the image that was confirmed on the pad: volume, the lighting keys above, and M0.
