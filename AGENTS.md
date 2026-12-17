# AGENTS.md — Inertial Sense SDK

Guidance for AI coding agents, and for the people who review their work, in the Inertial Sense SDK. It sets out how we write, test, document and commit code here. Where a rule exists for a reason that is not obvious, the reason is given, so you can apply it to cases this file does not list.

This repository is **public**. Everything you write here — code, comments, commit messages, PR descriptions — is read by customers and third parties. Nothing confidential, nothing under a vendor NDA, and no internal hostnames, credentials or bench details belong in it.

## What this repository is

The SDK is the C/C++ library and tooling that host software uses to talk to Inertial Sense products (IMX, GPX and their GNSS receivers), plus the parts of the protocol that the products' firmware compiles in.

| Path | What it is |
| --- | --- |
| `src/` | The SDK library: ISComm framing and parsing, data sets (`data_sets.h`), device and port management, logging, firmware updaters, CBOR. Cohesive subsystems have their own subdirectory (`protocol/`, `cbor/`, `util/`, `core/`). |
| `src/libusb`, `src/nanocbor`, `src/tl-expected`, `src/yaml-cpp` | Vendored third-party code. Do not edit or reformat it. |
| `cltool/` | The command-line tool. |
| `tests/` | GoogleTest unit tests (`test_*.cpp`, picked up by a glob in `tests/CMakeLists.txt`). |
| `ExampleProjects/` | Small, self-contained examples, each built by CI. |
| `python/`, `ROS/` | The Python package and the ROS bridges. |
| `scripts/` | Build, test and install scripts (`build_*.sh` / `.bat`, `build_manager.py`). |
| `tools/`, `hw-libs/`, `resources/`, `docs/` | Small utilities, hardware-side helpers shared with firmware, resource files, and documentation sources. |

Who consumes the code matters for every change: host applications (cltool, EvalTool, LogInspector, customer software) on Linux and Windows, and the products' firmware, which compiles a subset of `src/` (ISComm, `data_sets`, `protocol/`, the CBOR code) for microcontrollers.

## Build and test

```bash
scripts/build_is_sdk.sh                       # the library
scripts/build_unit_tests.sh                   # build the unit tests
scripts/build_unit_tests.sh --no-build --test # run them
scripts/build_cltool.sh                       # cltool
```

Windows uses the matching `.bat` scripts. CI (`.github/workflows/main.yml`) builds the library, unit tests, cltool, LogInspector and every example on both Linux and Windows. A change is not done until it builds and its tests pass on both; if you can only build one locally, say so rather than assuming the other.

Build directories belong outside the source tree or in a `build*/` directory the `.gitignore` already covers. Delete any build output you create inside the tree before committing.

## Code style

`code-style-guide.md` is **normative**: read it before writing C/C++ here. `.clang-format` owns mechanical formatting.

- **Format only what you change.** Much existing source predates `.clang-format` and does not conform. Running the formatter over a whole file rewrites thousands of unrelated lines and buries the real change. Format new files whole; in modified files, format your own lines only, and read the hunks to be sure the formatter did not touch neighbouring lines.
- **Match the neighbours.** Where the guide and the surrounding file disagree, the file usually wins — brace placement, `NULL` in a file that uses it throughout, column alignment in tables and enums. Look at three neighbours before "fixing" something.
- **Naming:** types and `enum class` enumerators `PascalCase`; functions and locals `camelCase`; private members `camelCase_`; constants and macros `UPPER_SNAKE_CASE`. Name timeouts, retry counts and buffer sizes as `constexpr` constants, with their unit in the name (`REPLY_TIMEOUT_MS`).
- TU-local helpers go in an anonymous namespace, not `static`. A function defined in a header is `inline`, not `static inline`.
- Do not create a source file for a single function, and do not add an abstraction until a second concrete case needs it.

## Documentation (Doxygen)

Only two comment forms are used for documentation: a `/** … */` block **preceding** what it documents, and a `//!< …` comment **trailing** a member, enumerator or parameter. `///`, `///<`, a preceding `//!` and `/*! */` are forbidden. A trailing comment that needs a second line becomes a preceding block.

The guide's §2.3, §2.5 and §2.7 require the following, and reviews check it:

- **Every function gets a full block** — public, private, `static` and anonymous-namespace alike. The block is a one-sentence purpose, a description of usage and of the implementation detail a reader of the body needs, an `@param` for **every** named parameter, and an `@return` (or `@retval`s) for every non-void function. A one-line `/** … */` is only for a function with no parameters that returns `void`.
- **Document a function once, at its definition**, so the contract is read beside the code. A header declaration of a function defined in a `.cpp` carries no block. Functions defined in a header, and declarations with no body (pure virtuals, callbacks, platform-implemented functions), are documented in the header.
- **Every file opens with a file block:** `@file`, `@brief`, one to three paragraphs on the file's role in the design (not a list of its functions), `@author` and the date of the file's first commit, and `@copyright Copyright (c) <first-year>-<current-year> Inertial Sense, Inc. All rights reserved.` Touching a file brings its block up to this form and its copyright end year up to date.
- When a signature changes, its block changes in the same commit, and the `@param` names must match the parameters.

Check this mechanically, not by eye: a grep for forbidden forms says nothing about whether a block exists or is complete.

## Comments describe the code as it is

Comments say what the code does and why it is that way, in the present tense. They are not a changelog. Keep out of comments: what the code used to do, that it was broken, measurements or logs from the debugging session, and the story of how a bug was found. This repository's readers have no context for last month's repair and should not have to read one to learn what a function does.

A short note on a non-obvious **constraint** is welcome — "the bootloader autobauds once and then ignores other rates". History belongs in the commit message, the PR description, or the test that pins the behaviour down.

## Unit tests

- Every behaviour change comes with a test that would fail without it, and every bug fix with a test that reproduces the bug. Put the test in `tests/test_<unit>.cpp`; a new file is found by the glob, so it needs no CMake change.
- Tests are deterministic and need no hardware, network or wall-clock timing. Inject time and I/O through the code's existing seams rather than sleeping.
- Prefer real recorded data (frames, logs) over hand-built bytes when testing a parser, so the test checks against what devices actually send.
- A test's name says the behaviour it pins ("ABadCrcIsRejected"), and its comments say why that behaviour matters. That is where the "why" of a fix lives.
- A fake port that claims `PORT_TYPE__COMM` must embed a whole `comm_port_t`; a smaller fake is written past its end. Run new tests under AddressSanitizer when they involve buffers or ports.
- Run the full suite, not only your new test, before you push.

## Generated files

Do not commit a file that a script or tool produces: re-running the tool regenerates it, and the copy in git drifts. Generate it in the CMake build instead, through a custom command that writes to the build directory.

The one exception is the CBOR registry sources (`src/cbor/cbor_registry*`, `src/cbor/dids/cbor_did_*`). Their generator lives outside this repository, so SDK users could not regenerate them; they are committed and regenerated whenever the registry changes, and CI checks they are current. Do not edit them by hand.

## Cross-platform compatibility

The same source builds for Linux (GCC/Clang), Windows (MSVC), and, for the subset the firmware uses, embedded targets (arm-none-eabi under Zephyr and bare metal).

- Code the firmware compiles (`ISComm.c`, `data_sets.*`, `protocol/`, the CBOR code) is C or C-compatible C++, uses no heap allocation, no exceptions, and no OS calls. Wire structures use fixed-width types and the existing packing macros, and are little-endian on the wire.
- Keep OS-specific code behind the existing platform files and `#if` guards (`_WIN32`, `__linux__`, `__APPLE__`, `__ZEPHYR__`, `PLATFORM_IS_EMBEDDED`). Do not call POSIX-only or Windows-only APIs from shared code.
- `data_sets.h` is a wire contract with deployed devices. Add fields and DIDs; do not reorder, resize or renumber existing ones.
- Do not assume `char` signedness, `long` width, path separators or case-sensitive file names.

## Organising new files

- Library code goes in `src/`, in the subdirectory of the subsystem it belongs to, or `src/` itself for a top-level component. A new subdirectory is for a cohesive subsystem of several files, not one file.
- Tests go in `tests/`, tools in `tools/` (or `cltool/` when they are cltool features), examples in `ExampleProjects/<N_Group>/<N_Name>/` (numbered in learning order, see `ExampleProjects/README.md`) with their own README, and listed in `IS_EXAMPLE_DIRS` in `ExampleProjects/CMakeLists.txt` so CI builds them (the configure fails if an example directory is in neither `IS_EXAMPLE_DIRS` nor `IS_EXAMPLE_DIRS_EXCLUDED`). Use `is_add_example()` from `ExampleProjects/cmake/is_example.cmake` for the CMake boilerplate.
- Vendored third-party code goes in its own directory under `src/`, unmodified, with its licence.

## Commits and pull requests

- A commit message is a subject line, a blank line, then a short body of paragraphs or bullets that says what changed and why. It should go into a squash merge without editing.
- **No hard line breaks inside a sentence or bullet** — break only between paragraphs, bullets and headings. No session URLs. No `Co-Authored-By:` trailer.
- Subjects start with the ticket key when there is one (`SN-1234: …`). Branches are named `SN-1234_short_description` (underscore, not slash).
- Pull requests target `develop`. Re-merge `develop` into your branch to stay current; do not rebase a branch others may have checked out.
- A change that another repository depends on is pushed first, and the PR says so and states the merge order.
- Never merge a pull request yourself; a maintainer merges.
