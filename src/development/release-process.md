---
order: 20
sidebar: Release Process
---
# Release Process

The core packages of AutoAPMS are released together: all seven share one version and are tagged and released at once. A release ends up in three places: a tag and a GitHub release in [auto-apms](https://github.com/AutoAPMS/auto-apms), an archived copy with its own DOI on [Zenodo](https://doi.org/10.5281/zenodo.14790307), and binary packages in the ROS 2 apt repositories.

Releases run in two GitHub Actions workflows of the core repository. The maintainer takes three decisions, highlighted below; everything else is automated.

<!-- markdown-link-check-disable -->
<div class="autoapms-figure">
  <img class="on-dark" loading="lazy" src="/images/release_flow.svg" alt="Release flow: the maintainer starts the release, edits the notes and merges the release pull request, and optionally approves the rosdistro step. GitHub Actions prepares the release, tags it and publishes the GitHub release, which Zenodo archives, notifies the integration repositories, which build from source at the tag, and runs bloom-release, which pushes to the release repository and opens the rosdistro pull requests">
  <img class="on-light" loading="lazy" src="/images/release_flow_light.svg" alt="Release flow: the maintainer starts the release, edits the notes and merges the release pull request, and optionally approves the rosdistro step. GitHub Actions prepares the release, tags it and publishes the GitHub release, which Zenodo archives, notifies the integration repositories, which build from source at the tag, and runs bloom-release, which pushes to the release repository and opens the rosdistro pull requests">
</div>
<!-- markdown-link-check-enable -->

## Versions

- AutoAPMS follows [Semantic Versioning](https://semver.org). A breaking change raises the major version, a new feature the minor version, a fix the patch version.
- Every `package.xml` of the core repository and `auto_apms_ros2behavior/setup.py` carry the same version.
- Tags have no prefix: `1.7.0`, not `v1.7.0`. The bloom configuration of the release repository relies on this.
- Releases are made from `master`. AutoAPMS aims to support every ROS 2 distribution from Jazzy on, and the same version is released into each of them.

## Make a release

1. **Start the release.** Run the workflow *Release (prepare)* (`release-prepare.yaml`) on `master` and choose which part of the version to raise. Leave *dry_run* on for a first look: the run summary shows the changelogs and the draft release notes, and nothing is pushed.

    ```bash
    gh workflow run release-prepare.yaml -R AutoAPMS/auto-apms -f bump=minor -f dry_run=false
    ```

    The workflow checks that CI passed on the head commit of `master`: the builds for every supported distribution and Lint. Set *ignore_failed_checks* to release anyway, for example when a check failed because of a package mirror. It then writes a *Forthcoming* section into every `CHANGELOG.rst` from the commit subjects, bumps the version with `catkin_prepare_release` and opens the pull request *Release X.Y.Z* with the label `release`. Unless you clear *rosdistro*, the pull request also gets the label `rosdistro`.

2. **Edit the notes and merge.** The description of the release pull request is the draft of the release notes (see [Release notes](#release-notes)). Turn it into text for users, check the changelogs in the diff and merge the pull request when CI passes. Merging is the release decision. The label `rosdistro` decides whether the release also goes into the ROS distributions: add or remove it before merging.

3. **Tag and release.** The workflow *Release* (`release.yaml`) starts on the merge. It tags the merge commit and publishes the GitHub release with the description of the pull request as notes. Zenodo archives every published release under the concept DOI 10.5281/zenodo.14790307, which `CITATION.cff` cites. In parallel it sends the release event to the [integration repositories](#integration-repositories).

4. **Approve the rosdistro step (optional).** Only if the pull request had the label `rosdistro`, the job *Release into rosdistro* waits for a maintainer to approve the environment `rosdistro`. Because GitHub does not notify you of a run you started yourself, the job *Ask for the rosdistro approval* mentions the reviewers of the environment in a comment on the release pull request. It then runs `bloom-release` for each distribution, one after another, which pushes to the release repository [ros2-gbp/autoapms-release](https://github.com/ros2-gbp/autoapms-release) and opens a pull request on [ros/rosdistro](https://github.com/ros/rosdistro). The links to the pull requests are added to the GitHub release.

5. **Wait for the binaries.** When the rosdistro maintainers merge the pull requests, the ROS build farm builds the packages. They appear in the ROS testing repository first and in the main apt repository after the next sync of the distribution.

Every step of *Release* skips what exists already: the tag, the GitHub release and a distribution that lists the version in rosdistro. To repeat a failed run, or to release a version into rosdistro later, start *Release* by hand with the version and set *rosdistro*:

```bash
gh workflow run release.yaml -R AutoAPMS/auto-apms -f version=1.8.0 -f rosdistro=true -f integrations=false
```

### Configuration

| Setting | Where | Value |
| --- | --- | --- |
| Environment `release` | Repository settings | Deployments from `master` only |
| Environment `rosdistro` | Repository settings | Deployments from `master` only, required reviewers |
| Secret `RELEASE_GITHUB_TOKEN` | Both environments | Classic personal access token of a maintainer with the scopes `public_repo` (`repo` if an integration repository is private) and `workflow`, and push access to the release repository. bloom pushes the sources including `.github/workflows` to the release repository, which GitHub refuses without `workflow` |
| Variables `RELEASE_GITHUB_USER`, `RELEASE_GIT_NAME`, `RELEASE_GIT_EMAIL` | Repository variables | Login of the token owner, author of the commits in the release repository |
| Variable `BLOOM_PULL_REQUESTS` | Repository variables | `true` to let bloom open the rosdistro pull requests; otherwise bloom only pushes to the release repository |
| Variable `RELEASE_DISTROS` | Repository variables | Optional, defaults to `jazzy lyrical rolling`; end-of-life distributions are skipped |

A fine-grained token does not work: it cannot open pull requests on ros/rosdistro.

### Release by hand

Without the workflows, the same release takes these commands on a clean checkout of `master`. The tools come from `python3-catkin-pkg` and `python3-bloom`.

```bash
.github/scripts/release.py changelog --since 1.7.0  # Forthcoming sections from the commit subjects
git commit -am "docs: changelogs for 1.8.0"
catkin_prepare_release --version 1.8.0             # Bumps, commits, tags and pushes
gh release create 1.8.0 --title 1.8.0 --notes-file notes.md --verify-tag --latest
for distro in jazzy lyrical rolling; do
  bloom-release --rosdistro "$distro" --track "$distro" autoapms
done
```

Run the bloom commands one after another, because they all push to the same release repository. `.github/scripts/release.py notes --since 1.7.0` prints a draft of the release notes.

## Release notes

The release notes are written for users. *Release (prepare)* drafts them from the commit subjects; Conventional Commits with a scope put the affected area in bold. Group the changes by kind and link the pull request:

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

*Features*, *Fixes*, *Performance* and *Refactoring* follow the commit types (see [Commit messages](./contributing.md#commit-messages)). Commits that do not follow the convention land under *Other changes* in the draft; sort them into the sections or drop them. Leave out a section that would be empty.

## Integration repositories

Each integration repository builds against a new release right after it is tagged, with the core built from source at the tag. The workflow `autoapms-release.yaml` in each repository does this. It runs on the `repository_dispatch` event `autoapms-core-released`, which carries the tag as `version` and which *Release* sends to every repository in the table. To send it by hand:

```bash
for repo in auto-apms-px4 auto_apms_nav2 auto_apms_ros2control; do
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
| [auto-apms-px4](https://github.com/AutoAPMS/auto-apms-px4) | Jazzy |
| [auto_apms_nav2](https://github.com/AutoAPMS/auto_apms_nav2) | Jazzy, Lyrical |
| [auto_apms_ros2control](https://github.com/AutoAPMS/auto_apms_ros2control) | Jazzy, Lyrical, Rolling |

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
      ros_distributions: jazzy lyrical rolling
      package_name: my_package
```
