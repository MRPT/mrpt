# Security Policy

## Supported versions

Security fixes are made on the `develop` branch and shipped in the next MRPT
3.x release. MRPT 2.x and older are no longer maintained.

## Reporting a vulnerability

Please **do not open a public issue** for a security problem.

Report it privately through GitHub instead: open the
[Security tab](https://github.com/MRPT/mrpt/security) of this repository and
click **"Report a vulnerability"**. If you cannot use GitHub, write to the
maintainer address listed in any `package.xml` of this repository.

Please include, if possible:

- the affected version or commit,
- the affected class, function or tool,
- a description of the problem and its impact,
- steps or a sample input file to reproduce it.

We will acknowledge the report, work on a fix in a private security advisory,
and coordinate the release and any public disclosure with you. Reporters are
credited in the advisory unless they prefer otherwise.

## Scope

MRPT reads many kinds of files and streams that may come from untrusted
sources: serialized objects (`CArchive`), rawlogs, metric maps, images, point
cloud files and configuration files. Memory-safety bugs (out-of-bounds reads or
writes, unbounded allocations, crashes) triggered by malformed input of this
kind are in scope.
