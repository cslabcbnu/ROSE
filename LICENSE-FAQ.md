# License FAQ

ROSE is licensed under the [PolyForm Noncommercial License 1.0.0](LICENSE).
This FAQ explains how the author reads that license in common situations.
It is a guide, not a change to the license: if this page and the [LICENSE](LICENSE) ever disagree, the LICENSE wins.

If your situation isn't listed, or you're unsure, email **heesn.jo@gmail.com**.

## Free: no commercial license needed

**Can I use ROSE for my personal projects?**
Yes, as long as there's no expected commercial application: personal study, hobby projects, private entertainment, experiments.

**Can I use ROSE for research or teaching?**
Yes. Use by educational institutions and public research organizations is free, whatever their funding source.

**Can a nonprofit, charity, or government institution use ROSE?**
Yes. The license explicitly permits use by charitable organizations, educational institutions, public research, public safety or health organizations, environmental protection organizations, and government institutions.

**Can I fork ROSE, modify it, and share my changes?**
Yes, for noncommercial purposes. Anyone you share it with must also get the LICENSE terms (or their URL) and the `Required Notice:` line.

**Can I write a blog post, tutorial, or video about ROSE?**
Yes.

## Commercial: a commercial license is needed

**I want to use ROSE at work, at a for-profit company. Even just internally?**
Yes, you need a commercial license. Internal use at a company is still commercial use.

**I'm a freelancer or agency using ROSE in a client project.**
That's commercial use. You need a commercial license.

**My personal side project makes money (ads, subscriptions, sales).**
Once a project earns revenue, or is built with that expectation, it's commercial use.

**I want to offer ROSE, or something built on it, as a hosted service.**
That needs a commercial license.

**Can my company evaluate ROSE before buying?**
Please email first. Short evaluations can usually be arranged as part of the conversation about a license.

**Why are the kernel modules GPL-2.0?**
Linux only lets GPL-licensed modules use the kernel interfaces ROSE needs (such as dma-buf), so
`rose_core`, `rose_cp210x` and `rose_dmatest` are GPL-2.0, and anyone may use them under GPL-2.0 terms.
Using ROSE with ROS 2 also needs the userspace components (`rmw_rose_cpp`, `heaphook`), which are
under the PolyForm Noncommercial License, so commercial use of ROSE as a whole still needs a commercial license.

**Can I use older releases under Apache-2.0?**
Yes. Releases up to and including v1.4.1 were published under Apache-2.0 (userspace) and GPL-2.0 (kernel),
and those releases stay under those terms. The PolyForm terms apply to later versions.

## About the commercial license

**How much does it cost?**
Pricing is negotiated case by case. See [COMMERCIAL.md](COMMERCIAL.md).

**Is ROSE "open source"?**
Not in the OSI sense, because the license restricts commercial use. ROSE is **source-available**: the code is public and free for noncommercial use.

**I used ROSE commercially without knowing. What now?**
Get in touch. Under the license, if you're notified of a violation for the first time, you have 32 days to come into compliance, for example by getting a commercial license.
