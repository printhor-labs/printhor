<p align="center">
  <img src="printhor-logo.svg" alt="Printhor" width="400" />
</p>

# Printhor logos

| File | What it is |
|---|---|
| [printhor-icon.svg](printhor-icon.svg) | The icon: a laboratory flask with a jointed arm inside it (a platform to experiment on motion and robotics), on its own dark tile. Printhor Studio uses it as it is (its favicon and header, copied by its build) |
| [printhor-community-icon.svg](printhor-community-icon.svg) | The icon of the Printhor community, drawn in white: a light bulb (an idea) whose glass is a cloud, wider than high, its puffs of uneven size on its top and sides only, gentle curves at the bottom, the neck and the base under its middle. Inside, the straight filament, lit (the green of the logo, as the bubbles of the flask), between the lead wires |
| [printhor-logo.svg](printhor-logo.svg) | The logo: the flask and the name, "PrinThor Firmware", its R inside an arc of the gear of the Rust logo (the firmware is written in Rust) |
| [printhor-labs-logo.svg](printhor-labs-logo.svg) | The logo of the community (the `printhor-labs` organization): the structure of the logo, with the bulb of the community icon in place of the flask and "Labs" in place of "Firmware" |
| [printhor-icon-discord.png](printhor-icon-discord.png) | The icon as a Discord server icon, which Discord crops to a circle: rendered from `printhor-icon.svg`, its background to the edges, the drawing within the circle. 1024 x 1024 (Discord asks at least 512 x 512) |
| [printhor-community-icon-discord.png](printhor-community-icon-discord.png) | The same for the icon of the community, rendered from `printhor-community-icon.svg` |
| [render.sh](render.sh) | Renders every PNG of the icons: the Discord ones here and the app icons of Printhor Studio (`printhor-studio/crates/studio-web/icons/`) |

The flask is one drawing in the icon and in the logo (the strokes of its outline, of the arm and of
its gripper, the joints as rings): only its colors change. The flask is white on the tile and blue
in the logo; the arm and the bubbles are the orange and the green of the logo in both.
The holes of the joints are cut out of the arm (a mask), so whatever is behind shows through them:
the tile in the icon, the page in the logo.

In the icons, the drawing is centred on its tile and as large as fits one of its strokes from the
tile's edge, rounded corners included.

No icon has an SVG of its own: every PNG is rendered from `printhor-icon.svg` or
`printhor-community-icon.svg` by `./render.sh` (it needs `rsvg-convert`), each icon placed on a page
by its size and offsets:

- Discord crops a server icon to a circle: the icon on a page of the tile's color, scaled and
  placed so that the smallest circle around the drawing, its centre on the drawing's axis, is
  concentric with the circle Discord crops to, one of the drawing's strokes inside it.
- The app icons of Studio (`any`, 192 and 512): the tile filling the image.
- Its Apple touch icon: the tile's color to the edges (iOS rounds the corners itself and shows no
  transparency), the drawing as on the tile.
- Its maskable icon: the tile's color to the edges, the smallest circle around the drawing on the
  safe zone (the circle of radius 40% of the size).

The numbers follow from the drawing: for that circle of radius `R` and centre (64, `cy`) in the
icon's units (128 for the whole icon), and a stroke of `t` (5 times the icon's scale), the Discord
width is `w = 1024 × 64 / (R + t)` rounded down to an even number, `left = 512 − w / 2` and
`top = 512 − cy × w / 128` (the flask: `R` 62.27, `cy` 69.8, `t` 6.06; the bulb: `R` 55.95, `cy`
63.55, `t` 5.45); the maskable one fits `R` to 204.8 of 512 the same way. If the bounds of a drawing
change, they change with them.

The logo has no background: it is drawn to be read on a light page and on a dark one. Each color is
the one of the most contrast on both at once (about 4.4:1 on white and on a dark page such as
`#0d1117`; no single color reaches much more on both). The name is drawn as a technical type (square
ends and corners, bowls of one radius); the R is as high as the o, on the base line, and the gear,
centered on it, is drawn clockwise from about 10 to 5 o'clock only: cut where it would come closer
than 5 to the o or to the E of the tagline. The flask is as high as the name and the
tagline together.

The logo of the community, `printhor-labs-logo.svg`, keeps the name and the gear as they are. Its
icon is the bulb of `printhor-community-icon.svg`, one drawing in both: blue where the icon is white,
the filament green in both. Like the flask, it is as high as the name and the tagline together,
and the space between its bounds and the name is the same. The tagline, "Labs", uses the type of
"Firmware" (its stroke, its cap height, its A, bowls of the same radius). It sits under "Thor",
from the axis of the T (the stem of its L under the stem of the T) to the right of the R, as
"Firmware" ends. The space between the bounds of its letters is the same (24.6, about the 25.5 of
"Firmware"). The gear stays clear of its S as it does of the E.

<p align="center">
  <img src="printhor-labs-logo.svg" alt="Printhor Labs" width="400" />
</p>

## The gear of the Rust logo

The gear of `printhor-logo.svg` is inspired on the Rust logo, by the Rust project
([rust-lang/rust-artwork](https://github.com/rust-lang/rust-artwork), `logo/rust-logo-gear-only.svg`),
distributed under the [Creative Commons Attribution 4.0 license (CC-BY 4.0)](https://creativecommons.org/licenses/by/4.0/).
Changes: scaled, recolored, only its arc from about 10 to 5 o'clock, without its mounts and holes.

The Rust logo is also a registered trademark of the Rust Foundation: its use must follow the
[Rust trademark policy](https://rustfoundation.org/policy/rust-trademark-policy/). This modification/inspiration is not
official, nor endorsed by the Rust project.
