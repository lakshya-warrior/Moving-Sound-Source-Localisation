# Code Repository Guidelines

This folder must contain the complete implementation of the project. All code must be organized in a clear, modular, and maintainable structure.

## 1. Code Structure

- Keep the project structure clean and logical.
- Use meaningful file and folder names.
- Separate code into modules, components, or services where appropriate.
- Avoid placing unrelated functionality in a single file.

## 2. Documentation Requirements

Every major component or module should be documented clearly. Include:

- purpose of the code,
- key functionality,
- assumptions made during implementation,
- dependencies and libraries used,
- input/output behavior where relevant.

## 3. Reproducibility

The project must be easy to replicate and run. A detailed guide for setup and execution should be provided in a file named `setup.md` or equivalent documentation.

This guide should include:

- installation steps,
- dependency requirements,
- environment setup,
- commands to run the project,
- expected output or behavior,
- troubleshooting guidance where necessary.

## 4. Code Quality Standards

- Write readable and professional code.
- Follow consistent naming conventions.
- Maintain clean formatting and indentation.
- Remove unused files or dead code.
- Keep comments meaningful and limited to necessary explanations.

## 5. AI Usage Disclosure

If AI tools are used in any part of the project, their use must be disclosed clearly. Include:

- the purpose of AI assistance,
- the prompt(s) used,
- a link to the relevant AI conversation or output, if available.

This ensures transparency and accountability.

## 6. Final Check

Before submission, confirm that the code is complete, organized, documented, and runnable with the provided instructions.

---

## Folder Index

**Final code: [`Testing_week_final/`](Testing_week_final).** Its [README](Testing_week_final/README.md) is the setup and run guide.

| Folder | Contents |
|---|---|
| `Testing_week_final/` | Final system used for the end evaluation: ESP32 firmware (`mic_node/`), node + fuse code, web dashboard, simulator, tests, results (`TEST_RESULTS.md`), security (`SECURITY.md`), PCB solder test (`SOLDER_TEST.md`) |
| `Testing_week0` … `Testing_week9` | Weekly iterations of the localisation code (`Testing_week9` is kept unchanged; the final code is a copy of it) |
| `Testing_week9_algos/` | Week 9 variant that adds MUSIC |
| `Testing_week10/` | Wi-Fi experiment (ESP32 over Wi-Fi, mu-law audio). Not used in the final system; results in `TEST_RESULTS.md` |
| `firmware/` | Early ESP32 / I2S microphone firmware (`4mic_i2squad`) |
| `misc/` | Standalone helper scripts (mic test, serial data collector) |

Enclosure CAD models and generators are in [`Demos/enclosure/`](../Demos/enclosure).

Raw recordings (WAV/CSV) are not in git; they are on the shared Google Drive (see `Demos/README.md`).
