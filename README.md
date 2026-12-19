# Super Mini Mill Simulator

A 3D simulator of the Haas Super Mini Mill that runs in the browser. It has the Next Generation Control (NGC) pendant, inch units, G-code editing and cutting, WIPS probing, VPS, the SMTC tool changer, and a 05-0002 vise.

Live site: https://super-mini-mill-sim.vercel.app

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
