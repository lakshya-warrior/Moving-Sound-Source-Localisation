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

| Folder | Contents |
|---|---|
| `Testing_week0` … `Testing_week10` | Weekly iterations of the sound-localisation code (week 9 algos variant: `Testing_week9_algos`, adds MUSIC) |
| `firmware/` | ESP32 / I2S microphone firmware (`4mic_i2squad`) |
| `enclosure/` | CAD models and generators for the node enclosure |
| `misc/` | Standalone helper scripts (mic test, serial data collector) |

The latest, most complete code is in `Testing_week10/` and `Testing_week9_algos/`.
