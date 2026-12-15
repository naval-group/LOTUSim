# AI Contribution Policy

This policy applies to every contribution to Naval Group open source repositories after its adoption date. Always follow the latest version of this document.

It sets a common baseline. Each project may complete or adapt it in its own repository, but section 1 (Legal basis) always applies.

This policy relies on contributors' good faith. Maintainers check what can be verified, such as the presence and format of disclosure trailers; they do not try to detect AI use.

## Definitions

**AI tool**: a generative tool based on a model trained on existing content.
Does not cover classic code generators or procedural tools (for example, code generated from ROS message definitions).

## 1. Legal basis

### 1.1 Use of AI tools

You may use AI tools to help you contribute, but you remain the author of your contribution and are fully responsible for it, whatever tools you used.

### 1.2 Rights and licensing

You have the right to contribute the content under the project license. This includes checking that the terms of use of your AI tool do not restrict how its output may be used.

## 2. Contribution conduct

### 2.1 Disclosure

If AI tools generated or significantly assisted your contribution, disclose it in the pull request description by adding this trailer:

```text
Assisted-by: AGENT_NAME:MODEL_VERSION
```

Changes that only affect the form of content you wrote yourself (spelling, formatting, translation, completion of a line you started) need no disclosure.

Example of a pull request description:

```text
Fix the sign of the buoyancy force in the hull model, which made light hulls sink.

Assisted-by: Claude:claude-opus-4
```

### 2.2 Human communication

Keep pull request descriptions, issues and comments concise, concrete and easy to read: say what changed and why. You may use AI tools to write them, but you are responsible for what you post, and no disclosure is needed.
Maintainers want to discuss with you, and may ask you to rewrite a description that does not meet these expectations.

### 2.3 Human Review and Responsibility

Contributors must review, understand, and take responsibility for all submitted contributions, including AI generated content. Do not generate large block of code blindly without proper review and testing. Contributions should be kept reasonably sized to allow for meaningful review.

### 2.4 Enforcement

The maintainers reviewing a pull request decide whether it follows this policy. A pull request that does not may be closed, with a link to this document.
