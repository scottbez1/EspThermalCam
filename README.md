# EspThermalCam

An ESPHome component that turns an ESP32-P4 into a host for USB thermal cameras of the Topdon TC001 / InfiRay P2 Pro
family. It does on the microcontroller what
[PyThermalCameraHASS](https://github.com/scottbez1/PyThermalCameraHASS) does on a Raspberry Pi:

- live false-colour picture on the device's own screen, through LVGL or a display lambda
- a normal ESPHome camera entity for Home Assistant, plus optional MJPEG for anything else
- temperature sensors: center, min, max, average, median, 90th percentile, and any region of the picture
- crosshair and hot/cold spot markers with temperatures, ten palettes

The target board is the Guition JC4880P443 (ESP32-P4, 480x800). It needs an ESP32-P4: the 5 MB/s these cameras send
does not fit through the full speed USB of the other chips.

> **Status:** works really well on real hardware: a Guition JC4880P443 with a rev 3.2 ESP32-P4 and a USB thermal
> camera, on ESPHome 2026.12.2. See [what was tested](#tested-on-hardware).

<img src="docs/guition-thermal-photo.jpg" width="360" alt="The Guition board showing a hand in false colors with crosshair and hot and cold markers, a temperature histogram below it, the center, min and max temperatures, and buttons and sliders for the color range">

## Getting started

[`examples/guition-jc4880p443.yaml`](examples/guition-jc4880p443.yaml) is a complete configuration for the Guition
board. Copy it, provide the secrets it names, and flash it. It shows the picture with a histogram, the readings in °F, and
buttons for an automatic or manual color range, with sliders for the manual one.

- **ESPHome version:** use 2026.12.2 or later. 2026.10.2 is too old to load the component.
- **Chip revision:** the example is for ESP32-P4 revision 3 and later (boards sold as "V3"). Set `engineering_sample: true`
  for older chips. The firmware of one does not run on the other: the board then restarts over and over, with an illegal
  instruction error from the bootloader. The bootloader and `esptool` print the revision.
- **USB port:** the camera goes straight into the *high speed* USB-C port; the full speed one is for power and
  flashing. See the [diagram](#usb-ports-on-the-guition-board) below.
- **Power:** power the board through the full speed USB-C port, or `VIN` on the 4 pin connector `CN2`. On the V1.0
  schematic both USB-C ports share one 5 V net (`USB5V_IN`), so the camera is then powered too, always on.
  - A battery or the 5 V pins of the expansion header run the board but **not** the camera: they sit behind the
    battery charger and do not reach that net.
  - Do not connect a second supply, such as a powered hub, to the high speed port. Nothing separates the two ports, so
    the supplies would feed into each other.
  - The supply carries the board, the camera and any battery charging. Use a decent one if the camera drops out.

### USB ports on the Guition board

![Back of the board with the pin header on the right: the upper USB-C port is full speed, for power and flashing; the lower one, next to the 4 pin connector, is high speed, for the thermal camera](docs/guition-usb-ports.svg)

Simplified and not to scale, after the interface description in Guition's specification sheet (V1.0). To check your
own board, unplug the camera and connect one port at a time to a computer: only the full speed port shows up as a "USB
JTAG/serial debug unit" (`303a:1001`).

### Checking that it works

In the log, a working camera looks like this, with a statistics line every 10 seconds at `DEBUG` level:

```
[I][uvc_thermal_camera]: Streaming 256x384 at 25.0 fps
[D][uvc_thermal_camera]: 25.0 fps, … ms per frame; dropped 0, incomplete 0, USB errors 0
```

25 fps needs the time per frame to stay below 40 ms.

### Tested on hardware

On the board above, with the 480x360 picture, overlay and histogram on the screen and sensors measuring every 200 ms:

| | |
|---|---|
| Frame rate | about 25 fps, all the camera sends |
| Processing | about 16 ms of the 40 ms available per frame; 13.5 ms without the histogram |
| Errors | no dropped or incomplete frames and no USB errors in the logs checked |

The device ran the camera and screen setup of the example, in a configuration of its own. Not tested on hardware:
chips before revision 3, rotation, other scales, and displays without LVGL.

### Keeping the picture smooth

- **Do not redraw readings with every frame.** Updating three LVGL labels 25 times a second raised the time per frame
  from 14 to 19 ms and made the picture visibly less smooth. An `update_interval` of `200ms` avoids that.
- **Limit Home Assistant separately.** A sensor filter such as `throttle_with_priority: 60s` slows down what is sent.
  Update the labels from `on_raw_value`, which runs before the filters. The example does both.

## Configuration

```yaml
external_components:
  - source: github://scottbez1/EspThermalCam
    components: [uvc_thermal_camera]

uvc_thermal_camera:
  name: Thermal Camera
```

| Option | Default | |
|---|---|---|
| `scale` | `1.875` | Size of the picture relative to the 256x192 sensor, 1 to 4 in steps of 0.125 (0.25 when rotated by 90 or 270). 1.875 gives 480x360, 2.5 gives 640x480. |
| `rotation` | `0` | `0`, `90`, `180` or `270` degrees clockwise. |
| `mirror` | `false` | Flip left and right. |
| `palette` | `ironbow` | `ironbow`, `inferno`, `magma`, `plasma`, `viridis`, `jet`, `hot`, `rainbow`, `white_hot`, `black_hot` |
| `image_source` | `preview` | `preview` colours the camera's own enhanced picture, as PyThermalCamera does. `radiometric` colours the measured temperatures. |
| `temperature_range` | automatic | `min_value` and `max_value` of the colour scale, for `radiometric` only. |
| `overlay` | | `crosshair`, `markers`, `labels` (all `true`), `temperature_unit` (`C` or `F`), `threshold` (`2.0`: how many degrees C the extremes must differ from the average to be marked). |
| `histogram` | `false` | Adds a [histogram](#histogram) below the picture. |
| `jpeg_quality` | `80` | 10 to 100. |
| `max_framerate` | `25` | Limit for the network streams. The screen always gets every frame. |
| `idle_framerate` | `0.1 fps` | How often Home Assistant's still image refreshes while nobody watches. |
| `update_interval` | `1s` | How often the sensors update. |
| `vid`, `pid` | any | Only use this USB device. |
| `controls` | all | Entities for changing settings while it runs, see [below](#controls). |
| `on_frame` | | Automation that runs for each new picture. |

### In Home Assistant

The device brings its camera, sensors and settings along. Left, a dashboard made from them; right, the device page:

<img src="docs/home-assistant-dashboard.jpg" width="400" alt="Dashboard with the live thermal picture and histogram, center and median temperature, a switch for streaming and a palette menu"> <img src="docs/home-assistant-entities.jpg" width="260" alt="Device page listing the temperature sensors, the settings for color range, overlay, palette and picture mode, and the connection state and frame rate">

### Controls

These entities are created by default, so they show up in Home Assistant without being listed. They remember their
state across restarts, and the options above only provide the state they start with the first time.

| `controls` key | Default name | |
|---|---|---|
| `streaming` | Camera Streaming | Switch. Stops the USB stream; the camera stays powered. |
| `palette` | Palette | Select. |
| `image_source` | Picture Mode | Select: `Built-in` or `Color-mapped`, which are `preview` and `radiometric` above. |
| `fixed_range` | Fixed Color Range | Switch. Off: the colors follow the scene. On: they span the two numbers below. |
| `range_min`, `range_max` | Color Range Min, Color Range Max | Numbers, at least 1 °C apart; one pushes the other along. |
| `crosshair` | Crosshair | Switch. |
| `markers` | Hot and Cold Markers | Switch. |
| `labels` | Temperature Labels | Switch, for the temperatures next to crosshair and markers. |
| `temperature_unit` | Overlay Unit | Select: `°C` or `°F`, for the labels in the picture only. |

Both picture modes are thermal. `Built-in` colors the picture the camera has already enhanced for viewing, so a color does
not stand for a certain temperature. `Color-mapped` colors the measured temperatures, using the color range; the range has
no effect on `Built-in`.

Rename a control or give it an ID with the usual options, or leave it out with `false`. `controls: false` leaves out all
of them.

```yaml
uvc_thermal_camera:
  controls:
    palette:
      name: Thermal Colors
      id: palette_select
    crosshair: false
```

### Histogram

`histogram: true` makes the picture about a seventh taller (480x360 becomes 480x416) and draws there how many pixels have
which temperature. The bars span the color range and have its colors, so they double as a legend; the first and last bar
include everything beyond the range. Heights are square roots, which keeps small spots visible. With the `Built-in`
picture, whose colors do not stand for temperatures, the bars are white and span the coldest to the hottest pixel.

Each bar covers a round span, such as 0.5 °F, in the unit of the labels. The span depends on the range, but is never less
than 0.1 °C or 0.2 °F: the values the tested camera really sends are about 0.08 °C apart, with holes that are smoothed
over. The scale below the bars has ticks at round temperatures.

### Picture

The network streams and the screen share one picture, including scale, rotation and overlay.

### Screen

```yaml
image:
  - platform: uvc_thermal_camera
    id: thermal_image
```

This is an ordinary ESPHome image that updates itself. Use it as `src` of an LVGL `image` widget. It is transparent
while no camera is connected. For landscape, set `rotation: 90` in `lvgl:` and `scale: 2.5` here. Keep LVGL's own image
zoom out of it: scaling in the component uses hardware, LVGL's does not.

Without LVGL, draw it in the display lambda and redraw on each frame:

```yaml
uvc_thermal_camera:
  on_frame:
    - component.update: panel

display:
  - platform: mipi_dsi
    id: panel
    update_interval: never
    auto_clear_enabled: false
    lambda: it.image(0, 0, id(thermal_image));
```

### Sensors

```yaml
sensor:
  - platform: uvc_thermal_camera
    type: center # min, max, average, p50, p90, framerate
    name: Center Temperature
  - platform: uvc_thermal_camera
    type: region
    name: Breaker 1
    x: 40
    y: 60
    width: 20
    height: 12
    statistic: max # min, max, average
```

Regions are in sensor pixels (256x192), before scale, rotation and mirror. Temperatures become unavailable when the
camera is unplugged or switched off. For the first seconds after it is plugged in, before it has calibrated itself,
the readings are not accurate.

### Connection state

```yaml
binary_sensor:
  - platform: uvc_thermal_camera # on while frames arrive
    name: Camera Connected
```

### Streaming to other services

ESPHome's own MJPEG server works with this camera and serves one viewer at a time:

```yaml
esp32_camera_web_server:
  - port: 8080
    mode: stream
```

## Supported cameras

Any USB video camera that offers 256x384 YUY2 with the camera's picture in the upper half and 16 bit temperatures
(Kelvin x 64) in the lower half. That is the Topdon TC001, the InfiRay P2 Pro and their relatives. If a connected
camera does not offer that format, the log says so.

## How it works

| Where | What |
|---|---|
| USB driver task, core 0 | Collects frames with Espressif's `usb_host_uvc`. If processing falls behind it drops frames, so delay does not build up. |
| Processing task, core 0 | Statistics, palette, hardware scaling and rotation (PPA), overlay, hardware JPEG. |
| Main loop, core 1 | Swaps in finished pictures (triple buffered) and publishes states, leaving the core to LVGL. |

## Tests

```sh
g++ -std=c++20 -O1 -fsanitize=address,undefined -Wall -Wextra -I components/uvc_thermal_camera \
  tests/test_thermal_frame.cpp -o /tmp/test_thermal_frame && /tmp/test_thermal_frame
esphome compile tests/no-lvgl.yaml
esphome compile examples/guition-jc4880p443.yaml # needs the secrets it names
```

## Credits

- [PyThermalCamera](https://github.com/leswright1977/PyThermalCamera) by Les Wright, and LeoDJ, who worked out
  [the frame format](https://github.com/LeoDJ/P2Pro-Viewer)
- [p2-viewer](https://github.com/stanelie/p2-viewer), whose notes on running a P2 Pro on the ESP32-P4 helped avoid
  several traps
- [espcontrol](https://github.com/jtenniswood/espcontrol) for the pinout of the Guition board
