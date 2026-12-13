#!/bin/sh
# Renders every PNG of the icons from the two icons of this folder, printhor-icon.svg and
# printhor-community-icon.svg (no icon has an SVG of its own): the Discord server icons here and
# the app icons of Printhor Studio. Needs rsvg-convert (librsvg).
#
# Run it again after changing an icon. The sizes and offsets below follow from the bounds of the
# drawings (see README.md): if those change, the numbers change with them.
set -eu
cd "$(dirname "$0")"
studio=../../printhor-studio/crates/studio-web/icons
tile='#10161f'

# Discord crops a server icon to a circle: the icon on a page of the tile's color, the smallest
# circle around its drawing (its centre on the drawing's axis) concentric with Discord's, one of the
# drawing's strokes inside it
rsvg-convert -b "$tile" --page-width 1024 --page-height 1024 -w 958 -h 958 --left=33 --top=-10 \
  printhor-icon.svg -o printhor-icon-discord.png
rsvg-convert -b "$tile" --page-width 1024 --page-height 1024 -w 1066 -h 1066 --left=-21 --top=-17 \
  printhor-community-icon.svg -o printhor-community-icon-discord.png

# Printhor Studio (its favicon and header are printhor-icon.svg itself, copied by the build).
# The app icons ("any"): the tile filling the image (the icon is 128 wide, its tile 120, from 4)
rsvg-convert --page-width 192 --page-height 192 -w 204.8 -h 204.8 --left=-6.4 --top=-6.4 \
  printhor-icon.svg -o "$studio/icon-192.png"
rsvg-convert --page-width 512 --page-height 512 -w 546.1333 -h 546.1333 --left=-17.0667 --top=-17.0667 \
  printhor-icon.svg -o "$studio/icon-512.png"
# The Apple touch icon: iOS rounds its corners itself and shows no transparency, so the tile's
# color to the edges, the drawing as on the tile
rsvg-convert -b "$tile" --page-width 180 --page-height 180 -w 192 -h 192 --left=-6 --top=-6 \
  printhor-icon.svg -o "$studio/apple-touch-icon.png"
# The maskable icon: the tile's color to the edges, the smallest circle around the drawing on the
# safe zone (the circle of radius 40% of the size around the centre: 204.8 of 512)
rsvg-convert -b "$tile" --page-width 512 --page-height 512 -w 420 -h 420 --left=46 --top=27 \
  printhor-icon.svg -o "$studio/icon-maskable-512.png"
