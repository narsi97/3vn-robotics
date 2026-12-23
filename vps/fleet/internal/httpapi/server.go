// Copyright 2026 3VN Systems
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Package httpapi serves the fleet view and accepts robot reports.
package httpapi

import (
	"crypto/sha256"
	"crypto/subtle"
	"encoding/json"
	"errors"
	"html/template"
	"net/http"
	"regexp"
	"strings"
	"time"

	"github.com/narsi97/3vn-robotics/vps/fleet/internal/store"
)

// maxBody caps a report. A fleet report is a few hundred bytes; anything
// larger is a mistake or an attack, and an unbounded read on a 2 GB box
// shared with nine other products is not something to leave open.
const maxBody = 32 << 10

// Field limits. The token is shared by every robot and sits on each
// robot's disk, so "has the token" is not the same as "is well behaved":
// a leaked token must not let anyone grow this process's memory or fill
// the page with a wall of text. The limits are generous next to what
// fleet_reporter.py sends (it already caps reasons at 8).
const (
	maxField   = 256
	maxReasons = 16
	maxReason  = 512
)

// robotIDPattern is hostname-shaped, because the reporter defaults
// robot_id to the hostname. Anything else in an ID is either a bug or
// someone trying to make one row look like another.
var robotIDPattern = regexp.MustCompile(`^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$`)

// Server is the HTTP surface.
type Server struct {
	store  *store.Store
	secret string
	// basePath is the unlisted prefix the shared Caddy strips. Routes are
	// registered without it; this is only used to build links in the page.
	basePath string
	tmpl     *template.Template
}

// New builds a Server. An empty secret disables ingest entirely rather
// than accepting unauthenticated writes — failing closed matters more
// than convenience for something reachable from the internet.
func New(st *store.Store, secret, basePath string) *Server {
	return &Server{
		store:    st,
		secret:   secret,
		basePath: strings.TrimSuffix(basePath, "/"),
		tmpl:     template.Must(template.New("fleet").Parse(fleetHTML)),
	}
}

// Routes returns the mux.
func (s *Server) Routes() http.Handler {
	mux := http.NewServeMux()
	mux.HandleFunc("/healthz", s.healthz)
	mux.HandleFunc("/api/telemetry", s.ingest)
	mux.HandleFunc("/api/fleet", s.fleetJSON)
	mux.HandleFunc("/", s.fleetPage)
	return mux
}

func (s *Server) healthz(w http.ResponseWriter, r *http.Request) {
	writeJSON(w, http.StatusOK, map[string]any{
		"status": "ok",
		"robots": s.store.Count(),
	})
}

// ingest accepts one robot's report.
func (s *Server) ingest(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodPost {
		writeJSON(w, http.StatusMethodNotAllowed, map[string]string{"error": "POST only"})
		return
	}
	if s.secret == "" {
		// No secret configured means no authenticated writes are
		// possible, so refuse rather than accept anything.
		writeJSON(w, http.StatusServiceUnavailable,
			map[string]string{"error": "ingest is not configured"})
		return
	}

	if !s.authorized(r) {
		writeJSON(w, http.StatusUnauthorized, map[string]string{"error": "bad token"})
		return
	}

	// MaxBytesReader rather than io.LimitReader: a truncated body happens
	// to fail JSON decoding today, but that is luck, not a limit. This
	// one errors explicitly and tells the server to stop reading.
	r.Body = http.MaxBytesReader(w, r.Body, maxBody)
	var report store.Report
	if err := json.NewDecoder(r.Body).Decode(&report); err != nil {
		var tooBig *http.MaxBytesError
		if errors.As(err, &tooBig) {
			writeJSON(w, http.StatusRequestEntityTooLarge,
				map[string]string{"error": "report too large"})
			return
		}
		writeJSON(w, http.StatusBadRequest, map[string]string{"error": "malformed report"})
		return
	}
	if strings.TrimSpace(report.RobotID) == "" {
		// A report nobody can attribute is worse than no report: it would
		// appear in the fleet view as an anonymous row.
		writeJSON(w, http.StatusBadRequest, map[string]string{"error": "robot_id is required"})
		return
	}

	if msg := validate(report); msg != "" {
		writeJSON(w, http.StatusBadRequest, map[string]string{"error": msg})
		return
	}

	if !s.store.Put(report) {
		writeJSON(w, http.StatusServiceUnavailable,
			map[string]string{"error": "fleet table is full of live robots"})
		return
	}
	writeJSON(w, http.StatusAccepted, map[string]string{"status": "recorded"})
}

// authorized checks the bearer token in constant time. Both sides are
// hashed first so the comparison is always over 32 bytes:
// subtle.ConstantTimeCompare returns early on a length mismatch, which
// would otherwise leak the secret's length. The "Bearer " scheme is
// required, not just trimmed if present, so a bare token in the header
// is refused like any other malformed credential.
func (s *Server) authorized(r *http.Request) bool {
	h := r.Header.Get("Authorization")
	const scheme = "Bearer "
	if len(h) <= len(scheme) || !strings.EqualFold(h[:len(scheme)], scheme) {
		return false
	}
	given := sha256.Sum256([]byte(h[len(scheme):]))
	want := sha256.Sum256([]byte(s.secret))
	return subtle.ConstantTimeCompare(given[:], want[:]) == 1
}

// validate returns why a report is refused, or "" if it is acceptable.
func validate(r store.Report) string {
	if !robotIDPattern.MatchString(r.RobotID) {
		return "robot_id must be 1-64 letters, digits, '.', '_' or '-'"
	}
	for _, f := range []string{r.SoftwareVersion, r.FirmwareVersion, r.GitCommit,
		r.RobotModel, r.HardwareTarget} {
		if len(f) > maxField {
			return "a field is too long"
		}
	}
	if len(r.Reasons) > maxReasons {
		return "too many reasons"
	}
	for _, reason := range r.Reasons {
		if len(reason) > maxReason {
			return "a reason is too long"
		}
	}
	return ""
}

func (s *Server) fleetJSON(w http.ResponseWriter, r *http.Request) {
	writeJSON(w, http.StatusOK, map[string]any{
		"robots":       s.store.List(),
		"generated_at": time.Now().UTC().Format(time.RFC3339),
	})
}

func (s *Server) fleetPage(w http.ResponseWriter, r *http.Request) {
	if r.URL.Path != "/" {
		writeJSON(w, http.StatusNotFound, map[string]string{"error": "not found"})
		return
	}
	w.Header().Set("Content-Type", "text/html; charset=utf-8")
	w.Header().Set("X-Content-Type-Options", "nosniff")
	// A cached fleet view is actively misleading about a live system.
	w.Header().Set("Cache-Control", "no-store")
	// This page is served under an unlisted path; keep it out of indexes
	// even if the path leaks.
	w.Header().Set("X-Robots-Tag", "noindex, nofollow")
	// The path is the only thing keeping this page unlisted, so never
	// hand it to another site in a Referer.
	w.Header().Set("Referrer-Policy", "no-referrer")
	// The page needs nothing but its own inline styles. Robot-supplied
	// text is escaped by html/template; this is the second line in case
	// a template change ever gets that wrong. Set here as well as by the
	// shared Caddy so the service is safe on its own.
	w.Header().Set("Content-Security-Policy",
		"default-src 'none'; style-src 'unsafe-inline'; base-uri 'none'; "+
			"form-action 'none'; frame-ancestors 'none'")
	_ = s.tmpl.Execute(w, map[string]any{
		"Robots":   s.store.List(),
		"BasePath": s.basePath,
		"Style":    template.CSS(tokensCSS + shellCSS + fleetCSS),
	})
}

func writeJSON(w http.ResponseWriter, code int, body any) {
	w.Header().Set("Content-Type", "application/json")
	w.Header().Set("Cache-Control", "no-store")
	w.Header().Set("X-Content-Type-Options", "nosniff")
	w.WriteHeader(code)
	_ = json.NewEncoder(w).Encode(body)
}
