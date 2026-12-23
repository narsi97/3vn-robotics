# vps/

The services that run on the shared 3VN VPS, in Go. A component of its own
([ADR-0007](../docs/decisions/0007-components.md)).

| Folder | What |
|---|---|
| `fleet/` | The fleet view: robots push their status to it, and it shows them. The CSS in `internal/httpapi/static/` is the course site's look, copied: change it there |
| `learner/` | Sign-in and saved lab progress for the course site |

[`deploy/`](../deploy/README.md) has how they are deployed beside the
other 3VN apps; `run-local.sh` runs them on a laptop with the site.

## Test it alone

```bash
make services-test
```

`go test` for both, in a `golang:1.23-alpine` container; nothing on the
host but Docker. CI also runs `go vet`, `gofmt` and the fleet's tests with
`-race` (`.github/workflows/ci.yml`, `learner.yml`).

## Interface

HTTP only. Nothing else in this repository imports from here.

- `fleet`: robots report their state over HTTP; writes need the ingest
  token.
- `learner`: sign-in for the course site, and each learner's lab progress.
