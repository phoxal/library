# Physical material presets

Use **Presets** in **Materials**, **Solid → Physics**, or **Environment → Ground** to select from the [24 bundled presets](presets.xml).
The first selection adds the preset to the owning source, and selecting the same preset again reuses its local definition if its physical values still match.
Use **Duplicate** when an assignment needs independent values.
Open a material from **Structure → Materials** to see its assignments, edit its values, or replace its uses before removal.

| Group | Presets |
| --- | --- |
| Plastics | ABS, acetal (POM), acrylic (PMMA), HDPE, nylon 6 (PA6), PETG, PLA, polycarbonate (PC), polypropylene (PP) |
| Metals | Aluminum 6061, brass C360, copper C110, gray cast iron, mild steel, stainless steel 304 |
| Rubber | Rubber, silicone rubber |
| Workshop and environment | Asphalt, Asphalt - Dry, Asphalt - Icy, Asphalt - Wet, birch plywood, concrete, soda-lime glass |

The general-purpose **Asphalt** preset uses the same values as **Asphalt - Dry**.

Densities represent typical grades or formulations.
Use a measured density or mass for a particular part when its grade, infill, moisture or manufacturing process matters.
Friction values are illustrative simulator inputs, and presets start with zero restitution.
For calibrated contact, tune those values against measurements for the surfaces involved.

## Density references

- Engineering plastics and print materials use representative values from the manufacturers. [GEHR technical data](https://www.gehrplastics.com/wp-content/uploads/2024/01/Lieferprogramm-202402.pdf), [Bülte thermoplastics data](https://www.bulte.com/en/technical-resources/technical-data), [Polymaker technical data](https://wiki.polymaker.com/polymaker-products/polymaker-filaments/technical-data-at-a-glance)
- Metal densities use published grade or family values, rounded where appropriate. [Sealum material table](https://sealum.com/metalcalculator), [Outokumpu Core range](https://www.outokumpu.com/en/products/product-ranges/core), [Copper Development Association C36000](https://alloys.copper.org/alloy/C36000), [Copper Development Association C11000](https://alloys.copper.org/alloy/C11000)
- The silicone rubber, birch plywood, concrete, glass and mild steel defaults follow representative product or design data. [Dow silicone rubber data](https://www.dow.com/documents/45/45-1528-01-silastic-dy-silicone-rubber.pdf), [Metsä Wood birch plywood data](https://www.metsagroup.com/contentassets/42b1c1d79c43410c8762dcd1c6cc31e1/metsa_wood_birch_plywood_product_datasheets_en.pdf), [The Concrete Centre design defaults](https://www.concretecentre.com/Resources/Concrete-Quarterly-New/Past-Issues/Concept4_UserGuide_Sept20.aspx), [Pilkington glass handbook](https://www.pilkington.com/-/media/pilkington/site-content/poland/trade/downloads/handbook_2014_eng.pdf)
- Rubber and the asphalt variants use the values from the [traction example](https://github.com/phoxal/examples/blob/main/motion-and-contact/material-traction/README.md).
