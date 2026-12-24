# Contributing to ROSE

Thanks for your interest in ROSE! Bug reports, ideas, and pull requests are all welcome.

## Before you open a pull request: sign the CLA

ROSE is available under the [PolyForm Noncommercial License](LICENSE) and also under [commercial licenses](COMMERCIAL.md).
To include your contribution in both, every contributor needs to agree to the [Contributor License Agreement](CLA.md) once.

- When you open your first pull request, the CLA bot will post a comment with a link.
- Read the CLA and sign by following the link (it takes about a minute, with your GitHub account).
- After that, all your future pull requests are covered.

Pull requests can't be merged until the CLA is signed. Under the CLA you keep the copyright to your work; you grant the project a license to use it.

## How to contribute

1. **Issues first for big changes.** For anything larger than a small fix, please open an issue to discuss it before you start, so effort isn't wasted.
2. **Fork and branch.** Create a branch from `main` with a descriptive name, for example `fix/parser-crash`.
3. **Keep changes focused.** One topic per pull request makes review faster.
4. **Add the license header** to new source files:
   ```
   // SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
   // Copyright (c) 2026 Heeseung Jo, AngryOvO
   ```
   Kernel module sources in `kernel/` use `GPL-2.0` instead, and headers shared
   between the kernel and userspace use `GPL-2.0 WITH Linux-syscall-note`.
5. **Describe your change** in the pull request: what it does, and why.

## Reporting bugs

Please include:

- what you expected to happen and what actually happened
- steps to reproduce
- your version of ROSE and your environment (OS, runtime version)

## Questions

Questions about licensing or commercial use: **heesn.jo@gmail.com**
