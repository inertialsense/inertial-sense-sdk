# Inertial Sense SDK — C++ Code Style Guide

> Scope: C/C++ source in the Inertial Sense SDK and the projects that embed it
> (EvalTool, cltool, firmware). This guide is **normative**. The key words **MUST**,
> **MUST NOT**, **SHOULD**, **SHOULD NOT**, and **MAY** are used in the RFC 2119 sense.
>
> Mechanical formatting (indent, braces, column width, include grouping) is owned by
> `.clang-format` and enforced in CI — this guide does not restate it beyond a summary.
> When this guide and `.clang-format` disagree, `.clang-format` wins for formatting.

---

## 1. Formatting (owned by `.clang-format`)

The SDK's `.clang-format` is the source of truth. For reference, it currently sets:

- `BasedOnStyle: Google`
- `IndentWidth: 4`, `UseTab: Never` — **4 spaces, never tabs**
- `ColumnLimit: 200`
- `IncludeBlocks: Regroup` — includes are grouped and sorted automatically
- `InsertNewlineAtEOF: true`

You **MUST** run `clang-format` (or the IDE equivalent) before committing. Do not
hand-format against the tool.

---

## 2. Documentation — Doxygen

Reference: <https://www.doxygen.nl/manual/docblocks.html>. Doxygen accepts several
comment styles; this project standardizes on **two** of them and forbids the rest so
that documentation is consistent and greppable.

### 2.1 The two allowed forms

| Purpose | Form | Position |
|---|---|---|
| Document the item that **follows** (file, class, struct, enum, function, standalone) | `/** … */` block | **before** the declaration |
| Document the item to its **left** (a member variable, enumerator, or parameter) | `//!< …` | **trailing**, same line |

That is the whole rule: **preceding documentation uses `/** */`; trailing
member/enumerator/parameter documentation uses `//!<`.**

### 2.2 Forbidden forms

You **MUST NOT** use:

- `///` or `///<` — the triple-slash forms (this is the most common mistake).
- `//!` as a *preceding* single-line block — use a `/** */` block instead.
- `/*! */` Qt-style blocks — use `/** */` (JavaDoc style) for consistency.

> Why `//!<` and not `///<` for trailing docs? Both are valid Doxygen, but the project
> standard pairs the JavaDoc preceding block (`/** */`) with the `//!<` trailing marker
> so the two roles are visually distinct and a simple search for `///` reliably finds
> style violations.

### 2.3 Preceding blocks — `/** */`

Every line begins with ` * `. Start with a one-sentence purpose; a blank line separates
it from the detailed description (or use `@brief` explicitly).

A function's block **MUST** contain:

- a one-sentence purpose;
- a description of how the function is used (who calls it, when, preconditions) and of
  the implementation detail a reader of the body needs;
- an `@param` for **every** named parameter, with its exact name (an inline `@p` does
  not count);
- an `@return`, or one `@retval` per value, for every function that returns a value.
  Constructors and destructors have none.

```cpp
/**
 * Enables or disables a known relay host.
 *
 * Disabled hosts remain listed by getRelayHosts() but contribute no ports. Enabling
 * spawns the SSE worker; disabling tears it down and evicts the host's ports.
 *
 * @param url      canonical or raw relay URL (normalized internally)
 * @param enabled  true to start contributing ports, false to stop
 */
void PortManager::setRelayHostEnabled(const std::string& url, bool enabled)
{
    ...
}
```

A single-line `/** … */` is allowed **only** for a function that takes no parameters and
returns `void`:

```cpp
/** Closes every port and forgets the relay hosts. */
void PortManager::clear()
```

Anything else gets the full block, however short the function:

```cpp
/**
 * Returns the number of ports currently managed.
 *
 * @return the count, relay ports included
 */
size_t PortManager::getPortCount() const
```

**Where a function is documented.** A function is documented **once, at its definition**,
so the contract is read beside the code that implements it:

- A function defined in a `.c`/`.cpp` file is documented there. Its declaration in the
  header carries **no** block.
- A function defined in a header (inline functions, templates, in-class bodies) is
  documented in the header.
- A declaration with no body in the project — a pure virtual, a callback or
  function-pointer member, a function the platform implements — is documented at the
  declaration.

### 2.4 Trailing member / enumerator / parameter docs — `//!<`

The `<` tells Doxygen the comment documents the item **to its left**. Per the Doxygen
manual these trailing blocks document **members and parameters only** — never the
struct/enum/class itself (that gets a preceding `/** */`).

```cpp
/** Active transport in use for a relay host. */
enum class RelayFeedType : uint8_t {
    Auto    = 0,  //!< negotiating; not yet connected via any transport
    SSE     = 1,  //!< push-based /api/events/devices stream is connected
    Polling = 2,  //!< polling fallback (SSE unavailable or failed)
};

struct RelayHostStatus {
    std::string  url;            //!< canonical "http://host:port" (no path)
    bool         enabled;        //!< true iff this host contributes ports
    size_t       deviceCount;    //!< number of devices reported by this host
};
```

If a trailing description needs more than one line, promote it to a preceding
`/** */` block above the member rather than wrapping a `//!<`.

Parameter docs **MAY** use the trailing form inline in a signature, but the `@param`
form in the function's preceding block (2.3) is preferred for readability.

### 2.5 File headers

Every translation unit and header **MUST** open with a file block, before the include
guard and the includes. `@file` and `@brief` document the file itself, so they live in a
preceding `/** */` block:

```cpp
/**
 * @file RelayPortFactory.h
 * @brief Discovers IS device ports through remote HTTP-based relay hosts.
 *
 * <The file's role in the larger design, and why it matters, for an engineer new to it.>
 *
 * <How it fits with its neighbours: who uses it, what it relies on and owns, its
 * constraints (threading, memory, targets), and where to look next.>
 *
 * @author <author of the file's first commit> on <date of that commit>
 * @copyright Copyright (c) <first-year>-<current-year> Inertial Sense, Inc. All rights reserved.
 */
```

- The description is one to three paragraphs about the file **as a unit**, in the present
  tense. It is not a list of the file's functions.
- `@author` and the date come from the file's first commit (or that of the code it was
  moved from). The copyright runs from that year to the current year; a single year when
  they are the same.
- Touching a file brings its block up to this form and its copyright end year up to date.

### 2.6 Common commands

Use `@`-prefixed commands (not `\`). The vocabulary in regular use:

`@file` `@brief` `@param` `@param[in]` `@param[out]` `@param[in,out]` `@return`
`@retval` `@tparam` `@note` `@warning` `@see` `@code`/`@endcode` `@deprecated` `@todo`.

### 2.7 What to document

- **Every function MUST be documented** with the block in 2.3: public, protected,
  private, `static` and anonymous-namespace functions alike, test fixtures, helpers and
  fakes included. Only `TEST`/`TEST_F` bodies, lambdas and `= default`/`= delete`
  declarations are exempt. "Trivial" is not an exemption: a short function still gets a
  purpose, its parameters and its return.
- Every class, struct and enum **MUST** have a preceding block; every member variable and
  enumerator **MUST** have a trailing `//!<` or a preceding block.
- Invariants, ownership, threading/locking assumptions and units **MUST** be stated
  where they apply.
- When you change a function — its signature or its behaviour — you **MUST** update its
  block in the same change. `@param` names must match the parameters.
- Proportion still matters: a short function's block is short. Say what a reader needs,
  not a restatement of the signature.
- Check documentation mechanically, not by eye: a search for forbidden forms says nothing
  about whether a block exists or is complete.

---

## 3. Naming

These reflect the prevailing SDK conventions. Match the **surrounding file** first; use
the following for new files and new symbols.

| Kind | Convention | Example |
|---|---|---|
| Type (class/struct/enum) | `PascalCase` | `RelayPortFactory`, `RelayHostStatus` |
| `enum class` enumerators | `PascalCase` | `RelayFeedType::Polling` |
| Function / method | `camelCase` | `discoverPorts()`, `bindPort()` |
| Local variable / parameter | `camelCase` | `portUrl`, `relayHost` |
| Private data member | `camelCase` with trailing `_` | `relayHosts_`, `pollInterval_` |
| Plain-struct public field | `camelCase`, no underscore | `RelayHostStatus::deviceCount` |
| Constant / `constexpr` / macro | `UPPER_SNAKE_CASE` | `DEFAULT_HTTP_PORT`, `MDNS_QUERY_INTERVAL_MS` |

Notes:
- The private-member trailing `_` is used by newer code (e.g. `RelayPortFactory`) but is
  **not** universal across the SDK. Do **not** mass-rename existing members; follow the
  file you are in, and prefer the trailing `_` in new code.
- **Do not** prefix interface/abstract types with `I` (no `IFoo`). Name the abstraction
  for what it is. Defer introducing abstractions until a second concrete case exists,
  and keep the class count low — prefer a singleton concrete factory over an interface
  hierarchy when there is one implementation.

---

## 4. Language & best practices (C++17)

**Const-correctness.** Mark methods `const` when they don't mutate observable state.
Pass read-only objects by `const&`. Prefer `const`/`constexpr` for values that don't change.

**References vs pointers.** Use a reference for a required, non-null argument; use a
pointer only when null is meaningful (optional/out param). Never return a raw owning pointer.

**Ownership & RAII.** Express ownership with `std::unique_ptr` (sole owner) or
`std::shared_ptr` (shared). Raw pointers/references are non-owning observers. Acquire
locks with `std::lock_guard`/`std::unique_lock`, never bare `lock()`/`unlock()`. Every
resource (socket, thread, file, mutex) **MUST** be released on every path, including
exceptions and early returns.

**`enum class`.** Prefer scoped enums over plain `enum`. Give them an explicit underlying
type when the width matters on the wire (`enum class … : uint8_t`).

**Modern keywords.** Use `nullptr` (not `NULL`/`0`), `override` on every overriding
method, `= default` / `= delete` for special members, `auto` where it aids readability.
Delete copy/move on non-copyable types (e.g. types owning a `std::thread`).

**Includes (IWYU).** Include what you use; don't lean on transitive includes. Keep the
public header's includes minimal — prefer forward declarations and push heavy includes
(`httplib.h`, `json.hpp`) into the `.cpp`. `IncludeBlocks: Regroup` will order them.

**Anonymous namespace.** Give internal (TU-local) helpers internal linkage via an
unnamed `namespace { … }` rather than `static` on each symbol.

**Error handling.** The SDK core avoids throwing across module boundaries. Prefer status
returns (`bool`, an out-param, or an enum/`std::optional`) for expected failures; reserve
exceptions for truly exceptional conditions and never let one escape a C ABI boundary or
a callback invoked by C code.

**Threading & locking.** Document which mutex guards what, and the lock order. Two rules
that have bitten this codebase specifically:
- **Do not hold a lock across a callback or blocking I/O.** Snapshot the data you need
  under the lock, release it, then invoke the callback / do the network/DNS work. Holding
  a factory mutex across `bindPort()`/`getaddrinfo()` froze the UI (SN-8175).
- **Never do network, DNS, or port I/O on the GUI thread.** Marshal it to the worker/IO
  thread (e.g. `QMetaObject::invokeMethod(obj, "slot", Qt::QueuedConnection)`).

**Magic numbers.** Name timeouts, intervals, retry counts, and buffer sizes as
`constexpr` (e.g. `OFFLINE_EVICT_MS`) rather than embedding literals at the call site.

---

## 5. References

- Doxygen — Documenting the code: <https://www.doxygen.nl/manual/docblocks.html>
- Doxygen — Special commands: <https://www.doxygen.nl/manual/commands.html>
- `.clang-format` in this directory (mechanical formatting, CI-enforced)
