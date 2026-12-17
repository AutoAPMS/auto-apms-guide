---
order: 20
sidebar: Release Process
---
# Release Process

The core packages of AutoAPMS are released together: all seven share one version and are tagged and released at once. A release ends up in three places: a tag and a GitHub release in [auto-apms](https://github.com/AutoAPMS/auto-apms), an archived copy with its own DOI on [Zenodo](https://doi.org/10.5281/zenodo.14790307), and binary packages in the ROS 2 apt repositories.

```mermaid
flowchart LR
    A[Changelogs] --> B[Version and tag]
    B --> C[GitHub release]
    C --> D[Zenodo DOI]
    B --> E[bloom-release]
    E --> F[rosdistro PRs]
    F --> G[apt packages]
    B --> H[Integration builds]
```

## Versions

- AutoAPMS follows [Semantic Versioning](https://semver.org). A breaking change raises the major version, a new feature the minor version, a fix the patch version.
- Every `package.xml` of the core repository and `auto_apms_ros2behavior/setup.py` carry the same version.
- Tags have no prefix: `1.7.0`, not `v1.7.0`. The bloom configuration of the release repository relies on this.
- Releases are made from `master`. The same version is released into every supported distribution: Jazzy, Kilted, Lyrical and Rolling.

## Make a release

Releases are made by a maintainer from a clean checkout of `master` whose CI has passed. The tools come from `python3-catkin-pkg` and `python3-bloom`.

1. **Write the changelogs.** Add a *Forthcoming* section to the `CHANGELOG.rst` of every package, generated from the commit subjects since the last tag:

    ```bash
    catkin_generate_changelog --skip-merges
    ```

    Remove entries that do not concern users (`docs`, `ci`, `test`, `style`, `chore`), reword the rest where needed and commit the changelogs.

2. **Bump the version and tag.** This renames *Forthcoming* to the new version and date, updates every `package.xml` and `setup.py`, commits, tags and pushes:

    ```bash
    catkin_prepare_release --bump minor  # or patch, major
    ```

3. **Publish the GitHub release.** Create a release for the new tag and mark it as the latest. Publishing it makes Zenodo archive the version under the concept DOI 10.5281/zenodo.14790307, which `CITATION.cff` cites.

4. **Release into the ROS distributions.** Run bloom once per distribution. Each run pushes to the release repository [ros2-gbp/autoapms-release](https://github.com/ros2-gbp/autoapms-release) and opens a pull request on [ros/rosdistro](https://github.com/ros/rosdistro):

    ```bash
    bloom-release --rosdistro jazzy --track jazzy autoapms
    bloom-release --rosdistro kilted --track kilted autoapms
    bloom-release --rosdistro lyrical --track lyrical autoapms
    bloom-release --rosdistro rolling --track rolling autoapms
    ```

    Run them one after another, because they all push to the same release repository.

5. **Build the integrations against the tag.** Send the release event to the integration repositories (see [Integration repositories](#integration-repositories)).

6. **Wait for the binaries.** When the rosdistro maintainers merge the pull requests, the ROS build farm builds the packages. They appear in the ROS testing repository first and in the main apt repository after the next sync of the distribution.

## Release notes

The release notes are written for users. Group the changes by kind, lead each entry with the affected area in bold and link the pull request:

```markdown
## Changes since 1.6.0

### Features
- **Executor**: ... (#NN)

### Fixes
- **TreeDocument**: ... (#NN)

## Breaking changes

- ...

## Upgrade notes

- ...
```

*Features*, *Fixes*, *Performance* and *Refactoring* follow the commit types (see [Commit messages](./contributing.md#commit-messages)). Leave out a section that would be empty.

## Integration repositories

Each integration repository builds against a new release right after it is tagged, with the core built from source at the tag. The workflow `autoapms-release.yaml` in each repository does this. It runs on the `repository_dispatch` event `autoapms-core-released`, which carries the tag as `version`. Send it to every repository in the table after tagging:

```bash
for repo in auto-apms-px4 auto_apms_nav2 auto_apms_ros2control auto_apms_behavior_codec; do
  gh api -X POST "repos/AutoAPMS/$repo/dispatches" \
    -f event_type=autoapms-core-released -F 'client_payload[version]=1.8.0'
done
```

To check a single repository against any tag, start the workflow by hand:

```bash
gh workflow run autoapms-release.yaml -R AutoAPMS/auto_apms_ros2control -f auto_apms_ref=1.7.0
```

| Repository | Distributions built at the tag |
| --- | --- |
| [auto-apms-px4](https://github.com/AutoAPMS/auto-apms-px4) | Jazzy, Kilted |
| [auto_apms_nav2](https://github.com/AutoAPMS/auto_apms_nav2) | Jazzy, Kilted, Lyrical |
| [auto_apms_ros2control](https://github.com/AutoAPMS/auto_apms_ros2control) | Jazzy, Kilted, Lyrical, Rolling |
| [auto_apms_behavior_codec](https://github.com/AutoAPMS/auto_apms_behavior_codec) | Jazzy, Kilted, Lyrical, Rolling |

The release does not start the apt builds of the integrations: they would still install the previous release until the new binaries are synced. They run again with the next push.

A new integration repository adds the workflow by calling the reusable workflow of the core:

```yaml [.github/workflows/autoapms-release.yaml]
name: AutoAPMS Release (source)

on:
  repository_dispatch:
    types: [autoapms-core-released]
  workflow_dispatch:
    inputs:
      auto_apms_ref:
        description: "Release tag of AutoAPMS/auto-apms"
        required: true

jobs:
  build_and_test:
    uses: AutoAPMS/auto-apms/.github/workflows/release-source-build-reusable.yaml@master
    with:
      auto_apms_ref: ${{ github.event.client_payload.version || inputs.auto_apms_ref }}
      ros_distributions: jazzy kilted lyrical rolling
      package_name: my_package
```
