# Super Mini Mill Simulator

A 3D simulator of the Haas Super Mini Mill that runs in the browser. It has the Next Generation Control (NGC) pendant, inch units, G-code editing and cutting, WIPS probing, VPS, the SMTC tool changer, and a 05-0002 vise.

Live site: https://super-mini-mill-sim.vercel.app

## Chips and coolant

`site/assets/chip-physics.js` simulates chips and coolant against the machine's real geometry.

- Chips leave the cutter where each tooth exits the material, at the cutter's surface speed, lifted by the flute helix (drills lift chips up the flutes; face mills throw them flat).
- They fly with gravity and air drag, then bounce off, slide down, or stick to the enclosure walls, door glass, table, vise, part, chip trough and spindle head, and stay where they land. Chips on the table, doors and head move with them.
- Coolant makes chips and surfaces wet: bounces are damped and chips cling to walls and glass. Dry chips bounce and collect on floors and ledges.
- Coolant jets hit the tool and are flung off the spinning cutter or run down onto the part. Droplets splash and run down steep surfaces. Flowing coolant flushes chips away from the cut and washes them down sloped surfaces.
- The chip auger (CHIP FWD) carries chips in the trough to the chip bin.

## Side doors

The left and right side panels are hinged doors. Each one swings out about 100° on hinges at its rear edge.

- Open or close a side door by clicking it in the Overview, with its button in the view toolbar, or with F2 on its row of the control's Devices page (Current Commands).
- The side doors are interlocked like the front door. Opening one during a run causes a door hold, and CYCLE START is refused until every door is closed.
- Chips collide with the doors as they swing, and chips stuck to the door glass move with the doors.

## Run it locally

The site is static files in `site/`. Serve that folder with any web server, for example:

```bash
python3 -m http.server 4173 --directory site
```

Then open http://localhost:4173.

## Deploy

`site/` deploys as-is to any static host (Vercel, Netlify, GitHub Pages).

## Credits

This started as an English fork of [haasvf2-web](https://haasvf2-web.vercel.app/), which was reworked into the Super Mini Mill.

This is an unofficial fan project. It is not affiliated with or endorsed by Haas Automation, Inc. Haas and the Haas logo are trademarks of Haas Automation, Inc.
