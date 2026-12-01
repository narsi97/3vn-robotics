# 3VN learner service: Google sign-in and lab progress for the course.
#
# House style, matching the fleet view: multi-stage golang-alpine ->
# alpine, CGO_ENABLED=0, non-root numeric UID, standard library only.
# It runs on the shared 1 vCPU / 2 GB VPS, so a static binary and a
# directory of small JSON files, nothing with a server of its own.
FROM golang:1.23-alpine AS build
WORKDIR /src

# No external dependencies; the layer is here so that stays cheap to keep.
COPY go.mod ./
RUN go mod download

COPY . .
RUN go vet ./... && go test ./... \
 && CGO_ENABLED=0 GOOS=linux go build -trimpath -ldflags="-s -w" -o /out/learner ./cmd/learner

FROM alpine:3.20
# ca-certificates: it calls Google over TLS. apk upgrade: base images lag
# Alpine's security fixes.
RUN apk upgrade --no-cache && apk add --no-cache ca-certificates

# Non-root numeric UID. The only thing it writes is /data, a volume the
# compose fragment mounts; the rest of the filesystem runs read-only.
RUN adduser -D -H -u 10002 app && mkdir /data && chown 10002:10002 /data && chmod 700 /data
COPY --from=build /out/learner /usr/local/bin/learner

USER 10002
EXPOSE 8080
VOLUME /data

# 127.0.0.1, never localhost -- house rule (localhost resolves to ::1
# first in a container, and the binary binds IPv4).
HEALTHCHECK --interval=10s --timeout=3s --retries=6 \
  CMD wget -qO- http://127.0.0.1:8080/healthz >/dev/null || exit 1

ENTRYPOINT ["/usr/local/bin/learner"]
