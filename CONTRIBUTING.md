# Contributing to AutoAPMS

Contributions are welcome: bug reports, fixes, new behavior tree nodes, integrations and documentation. The
[contributing guide](https://autoapms.github.io/auto-apms-guide/development/contributing) has the details; in short:

- Open an issue before larger changes, and keep a pull request to one topic.
- Install the [pre-commit](https://pre-commit.com) hooks (`pre-commit install`). They check clang-format, black (line
  length 120), cmakelint and actionlint.
- Write commit subjects as [Conventional Commits](https://www.conventionalcommits.org) (`feat(behavior_tree): ...`,
  `fix: ...`, `docs: ...`). They feed the changelogs and the release notes.
- Add tests for what you change and make sure CI passes. AutoAPMS aims to support every ROS 2 distribution from Jazzy on,
  and CI builds and tests the core on each of them.

Releases are made by the maintainers with the workflows `release-prepare.yaml` and `release.yaml`, as described in the
[release process](https://autoapms.github.io/auto-apms-guide/development/release-process).

## License

Any contribution that you make to this repository will
be under the Apache 2 License, as dictated by that
[license](http://www.apache.org/licenses/LICENSE-2.0.html):

~~~
5. Submission of Contributions. Unless You explicitly state otherwise,
   any Contribution intentionally submitted for inclusion in the Work
   by You to the Licensor shall be under the terms and conditions of
   this License, without any additional terms or conditions.
   Notwithstanding the above, nothing herein shall supersede or modify
   the terms of any separate license agreement you may have executed
   with Licensor regarding such Contributions.
~~~
