# Phoxal Library

The Library contains reusable schema 1 Components, Systems, Behaviors, Scenes, and physical materials for [Phoxal Studio](https://github.com/phoxal/studio).
Open **Library** in Studio to find a definition.
Choose **Make Editable Copy** to bring it into a local project for modification.

## Install a snapshot

~~~sh
phoxal-studio library fetch
phoxal-studio library search "rover" --kind system
~~~

A Project selects one exact Library tag and commit.
Use `phoxal-studio project fetch path/to/project.xml` to restore its pinned snapshot.
Studio can bundle the selected snapshot for offline use.
Publish new snapshots with immutable Git tags after the catalog checks pass.

## Browse the catalog

| Definition | Examples |
| --- | --- |
| [Components](components/) | [DDSM115 wheel](components/motion-and-mechanics/ddsm115/component.xml), [OAK-D Lite AF](components/sensing/oak-d-lite-af/component.xml), [UR5e arm](components/robots/ur5e/component.xml), [ESP32 DevKitC](components/computing-and-communications/esp32-devkitc-v4/component.xml) |
| [Systems](systems/) | [Robot V1](systems/robots/robot-v1/system.xml), [Mobile Collector](systems/robots/mobile-collector/project.xml), [UR5e electric gripper](systems/robots/ur5e-electric/system.xml), [UR5e vacuum tool](systems/robots/ur5e-vacuum/system.xml) |
| [Behaviors](behaviors/) | [Blink](behaviors/blink/behavior.xml), [Differential Drive](behaviors/differential-drive/motion/behavior.xml), [Odometry](behaviors/differential-drive/odometry/behavior.xml), [Joint Position](behaviors/joint-position/behavior.xml) |
| [Scenes](scenes/) | [Packaging line](scenes/packaging-line/scene.xml) |
| [Materials](materials/presets.xml) | Presets for Solids and ground, including asphalt and rubber contact materials |

Definitions describe the modeled parts and capabilities.
A passive part or proxy can be useful for layout and simulation.
Confirm physical interfaces, electrical behavior, and protective functions against the actual hardware before use.
The Robot V1 System models installed occurrences, while procurement and physical integration belong to the separate robot application.
Use Studio's Bill of Materials for the installed parts.

## Contribute a definition

- Put reusable Components and Systems under their matching catalogs as `component.xml` or `system.xml`.
- Add a searchable name, category, tags, and description in the definition.
- Keep source geometry, asset provenance, and license files with the package.
  An integrated Component's optional Driver belongs beside its definition at `driver/Cargo.toml`.
- Put a reusable Behavior in `behaviors/<name>/`, a reusable Scene in `scenes/<name>/`, and complete instructional journeys in [Phoxal Examples](https://github.com/phoxal/examples).
- Check proposed snapshots with [the catalog validation script](.github/check-snapshot.sh) and the Studio build selected by [CI](.github/workflows/ci.yml).

## License

Original Phoxal source code, digital models, and documentation use the [MIT License](LICENSE).
Third-party assets and vendored changes retain the terms recorded in [NOTICE](NOTICE) and in their accompanying license and provenance files.
Keep the applicable notices when redistributing Library files.
