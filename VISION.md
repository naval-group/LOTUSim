## LOTUSim Vision

LOTUSim is the first open-source simulation tool released by a major player in French naval defence. Its purpose is to federate research and development around multi-agent
naval simulation, across both military and civil domains.

This document sets out where LOTUSim stands today and where it is heading. It complements, and does not replace, the contribution rules.

LOTUSim was born from the work of Naval Group PhD students, in France and around the world, at IRL CROSSING in Australia and at Naval Group Far East in Singapore. Together we decided to offer a shared environment so that PhD students could focus on their research rather than on coding a simulation bench. What started with PhD students quickly proved useful well beyond them : to research engineers, algorithm designers and R&D teams at large.

That is the mission: to make the work of algorithm designers, research engineers,
human-factors specialists and roboticists simpler and more effective, by giving them a common playground for their work.

## Philosophy & Governance

A LOTUSim Governance Committee, established within Naval Group, oversees the
overall coherence of the project's developments. In the future, the committee
may include external personas (key partners or major contributors).

The committee publishes a roadmap highlighting priority topics and features,
based on:
- Internal needs within Naval Group,
- Partner priorities,
- And community-driven contributions.

New ideas that enrich LOTUSim are always welcome, even if they are not listed
on the roadmap.

The LOTUSim Governance Committee ensures:
- Technical consistency of the project core,
- Validation of contributions,
- Release publication in alignment with the roadmap.

How to contribute: [`CONTRIBUTING.md`](CONTRIBUTING.md)

## Current Focus

In early 2027, we concentrate on consolidation:

- **Technical debt.** We are paying down the technical debt identified with the help of AI tools.
- **APIs.** We keep stabilising LOTUSim's APIs, so that users and contributors can build on them with confidence.

After that, we will most likely work on Naval Group internal models. Their publication will be reviewed by an internal committee.

## Delivered So Far

The previous period delivered:

- A first set of open, non-sensitive platform models made available to the R&D community, among them BlueROV2, RexROV2, LRAUV, WAM-V and the x500 drone.
- Public sensor models: AIS, IMU, radar and subsea pressure.
- A graphical interface to create, edit, save and launch scenarios without manual scripting: place vessels on a map and configure them.

These open models are a deliberate choice. LOTUSim exists so that the community does not have to confine itself to a handful of in-house models: we open what can be opened, and we invite others to bring the rest.

## Architecture & Technology Stack

LOTUSim's technical choices serve three objectives: openness (open-source, built on open standards), modularity (add or swap models, sensors and algorithms) and flexibility (configure the simulation to fit your need). The core, governed by Naval Group, holds the architecture, the interfaces and the foundational bricks, and we remain firm there: the main directions are ours to set and to carry.
Around that core, models, sensors and scenarios are open to community contribution.

Full details: [LOTUSim Architecture wiki](https://github.com/naval-group/LOTUSim/wiki/LOTUSim-Architecture).
