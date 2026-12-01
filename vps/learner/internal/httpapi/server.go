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

// Package httpapi is the learner service's HTTP surface: sign in with
// Google, sign out, and the progress the lab keeps.
//
// The shared Caddy strips "<course>/api" before a request gets here, so
// routes are registered at the root. The course site is static and on the
// same origin, which is what lets the session cookie be SameSite=Strict
// and every call be same-origin: no CORS at all.
//
// Layers, each of which has to fail before a request does harm:
//   - the session cookie is HttpOnly, Secure, SameSite=Strict, scoped to
//     the course's path, sealed with an HMAC, and revocable (sign-out
//     bumps a generation that every session carries);
//   - every request that changes anything must also come from the
//     course's own origin (Origin header) and carry a custom header a
//     cross-site form cannot send;
//   - the sign-in flow uses state, nonce and PKCE, and the return address
//     is checked to be a path inside the course, never another site;
//   - bodies are size-capped, lesson ids and task numbers are validated
//     and clipped, and each client is rate-limited;
//   - responses forbid framing, sniffing, caching and referrers.
package httpapi

import (
	"encoding/json"
	"errors"
	"html"
	"io"
	"log"
	"net"
	"net/http"
	"net/url"
	"strings"
	"time"

	"github.com/narsi97/3vn-robotics/vps/learner/internal/oidc"
	"github.com/narsi97/3vn-robotics/vps/learner/internal/signed"
	"github.com/narsi97/3vn-robotics/vps/learner/internal/store"
)

const (
	sessionTTL = 30 * 24 * time.Hour
	loginTTL   = 10 * time.Minute
	maxBody    = 64 << 10
	// CSRFHeader must be on every request that changes something. A
	// cross-site <form> cannot set a header, and a cross-site fetch that
	// sets one needs a CORS preflight this service never answers.
	CSRFHeader = "X-3VN-Request"
)

// Config is what the server needs.
type Config struct {
	// PublicURL is the course as learners reach it, e.g.
	// https://3vnsystems.com/robotics. The API is PublicURL + "/api".
	PublicURL  *url.URL
	Provider   *oidc.Provider
	Sealer     *signed.Sealer
	Store      *store.Store
	TrustProxy bool // take the client address from X-Forwarded-For (behind Caddy)
	Now        func() time.Time
}

// Server is the HTTP surface.
type Server struct {
	cfg     Config
	base    string // the course's path, no trailing slash: "/robotics"
	origin  string // "https://3vnsystems.com"
	secure  bool
	general *limiter
	auth    *limiter
}

// New builds a Server.
func New(cfg Config) *Server {
	if cfg.Now == nil {
		cfg.Now = time.Now
	}
	u := cfg.PublicURL
	return &Server{
		cfg:     cfg,
		base:    strings.TrimSuffix(u.Path, "/"),
		origin:  u.Scheme + "://" + u.Host,
		secure:  u.Scheme == "https",
		general: newLimiter(120, 60),
		auth:    newLimiter(20, 10),
	}
}

// RedirectURL is the callback address to register with Google.
func RedirectURL(public *url.URL) string {
	return strings.TrimSuffix(public.String(), "/") + "/api/auth/google/callback"
}

// Routes returns the handler.
func (s *Server) Routes() http.Handler {
	mux := http.NewServeMux()
	mux.HandleFunc("/healthz", s.healthz)
	mux.HandleFunc("/auth/google/start", s.limited(s.auth, s.start))
	mux.HandleFunc("/auth/google/callback", s.limited(s.auth, s.callback))
	mux.HandleFunc("/auth/signout", s.limited(s.general, s.signout))
	mux.HandleFunc("/me", s.limited(s.general, s.me))
	mux.HandleFunc("/progress", s.limited(s.general, s.progress))
	mux.HandleFunc("/account", s.limited(s.general, s.account))
	return headers(mux)
}

// headers sets what every response carries.
func headers(next http.Handler) http.Handler {
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		h := w.Header()
		h.Set("X-Content-Type-Options", "nosniff")
		h.Set("X-Frame-Options", "DENY")
		h.Set("Content-Security-Policy", "default-src 'none'; style-src 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
		h.Set("Referrer-Policy", "no-referrer")
		h.Set("Cache-Control", "no-store")
		h.Set("Cross-Origin-Resource-Policy", "same-origin")
		h.Set("X-Robots-Tag", "noindex, nofollow")
		next.ServeHTTP(w, r)
	})
}

func (s *Server) limited(l *limiter, next http.HandlerFunc) http.HandlerFunc {
	return func(w http.ResponseWriter, r *http.Request) {
		if !l.allow(s.clientIP(r)) {
			w.Header().Set("Retry-After", "30")
			writeJSON(w, http.StatusTooManyRequests, map[string]string{"error": "slow down"})
			return
		}
		next(w, r)
	}
}

// clientIP is the address to rate-limit. Behind Caddy the connection is
// Caddy's; Caddy appends the real client to X-Forwarded-For, so the last
// entry is the one a client cannot forge. Without TrustProxy the header is
// ignored entirely.
func (s *Server) clientIP(r *http.Request) string {
	if s.cfg.TrustProxy {
		if xff := r.Header.Get("X-Forwarded-For"); xff != "" {
			parts := strings.Split(xff, ",")
			if ip := net.ParseIP(strings.TrimSpace(parts[len(parts)-1])); ip != nil {
				return ip.String()
			}
		}
	}
	host, _, err := net.SplitHostPort(r.RemoteAddr)
	if err != nil {
		return r.RemoteAddr
	}
	return host
}

func (s *Server) healthz(w http.ResponseWriter, r *http.Request) {
	writeJSON(w, http.StatusOK, map[string]string{"status": "ok"})
}

// ---------------------------------------------------------------- cookies

func (s *Server) sessionName() string {
	if s.secure {
		return "__Secure-3vn-session" // a browser refuses it over plain HTTP
	}
	return "3vn-session"
}

const loginCookie = "3vn-login"

func (s *Server) setCookie(w http.ResponseWriter, name, value, path string, maxAge int, same http.SameSite) {
	http.SetCookie(w, &http.Cookie{
		Name: name, Value: value, Path: path, MaxAge: maxAge,
		HttpOnly: true, Secure: s.secure, SameSite: same,
	})
}

type loginState struct {
	State    string `json:"s"`
	Nonce    string `json:"n"`
	Verifier string `json:"v"`
	Return   string `json:"r"`
}

type session struct {
	Learner    string `json:"u"`
	Generation int    `json:"g"`
}

// current returns the signed-in learner, or nil. A session that no longer
// matches its learner (signed out, deleted) is cleared.
func (s *Server) current(w http.ResponseWriter, r *http.Request) *store.Learner {
	c, err := r.Cookie(s.sessionName())
	if err != nil {
		return nil
	}
	var sess session
	if err := s.cfg.Sealer.Open("session", c.Value, &sess); err != nil {
		s.clearSession(w)
		return nil
	}
	l, err := s.cfg.Store.Get(sess.Learner)
	if err != nil || l.Generation != sess.Generation {
		s.clearSession(w)
		return nil
	}
	return l
}

func (s *Server) clearSession(w http.ResponseWriter) {
	s.setCookie(w, s.sessionName(), "", s.base+"/", -1, http.SameSiteStrictMode)
}

// ---------------------------------------------------------------- sign in

// safeReturn is where to send the learner after signing in: a path inside
// the course, or the course's front page. Never an absolute URL, never
// "//elsewhere", never a backslash a browser might read as a slash.
func (s *Server) safeReturn(raw string) string {
	home := s.base + "/"
	if raw == "" || len(raw) > 512 || strings.ContainsAny(raw, "\\\r\n\t") {
		return home
	}
	u, err := url.Parse(raw)
	if err != nil || u.Scheme != "" || u.Host != "" || u.User != nil {
		return home
	}
	if !strings.HasPrefix(u.Path, home) || strings.HasPrefix(u.Path, "//") ||
		strings.Contains(u.Path, "/../") || strings.HasPrefix(u.Path, s.base+"/api/") {
		return home
	}
	return u.RequestURI()
}

func (s *Server) start(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodGet {
		writeJSON(w, http.StatusMethodNotAllowed, map[string]string{"error": "GET only"})
		return
	}
	st := loginState{
		State:    oidc.Random(32),
		Nonce:    oidc.Random(32),
		Verifier: oidc.Random(48),
		Return:   s.safeReturn(r.URL.Query().Get("return")),
	}
	sealed, err := s.cfg.Sealer.Seal("login", loginTTL, st)
	if err != nil {
		http.Error(w, "internal error", http.StatusInternalServerError)
		return
	}
	// Lax, not Strict: the callback is a top-level navigation coming back
	// from Google, a different site, and Strict would withhold the cookie
	// on exactly that request.
	s.setCookie(w, loginCookie, sealed, s.base+"/api/auth/", int(loginTTL.Seconds()), http.SameSiteLaxMode)
	http.Redirect(w, r, s.cfg.Provider.AuthCodeURL(st.State, st.Nonce, st.Verifier), http.StatusFound)
}

func (s *Server) callback(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodGet {
		writeJSON(w, http.StatusMethodNotAllowed, map[string]string{"error": "GET only"})
		return
	}
	// The login cookie is single-use: cleared whatever happens next.
	s.setCookie(w, loginCookie, "", s.base+"/api/auth/", -1, http.SameSiteLaxMode)

	c, err := r.Cookie(loginCookie)
	var st loginState
	if err != nil || s.cfg.Sealer.Open("login", c.Value, &st) != nil {
		s.failed(w, "That sign-in link has expired. Please try again.", s.base+"/")
		return
	}
	q := r.URL.Query()
	if e := q.Get("error"); e != "" {
		// Usually the learner pressed Cancel at Google.
		s.failed(w, "Sign-in was cancelled.", st.Return)
		return
	}
	if q.Get("state") == "" || q.Get("state") != st.State || q.Get("code") == "" {
		s.failed(w, "That sign-in did not match the one started here. Please try again.", st.Return)
		return
	}
	claims, err := s.cfg.Provider.Exchange(r.Context(), q.Get("code"), st.Verifier, st.Nonce)
	if err != nil {
		log.Printf("sign-in refused: %v", err)
		s.failed(w, "Google's answer could not be verified. Please try again.", st.Return)
		return
	}
	email := ""
	if claims.EmailVerified {
		email = claims.Email // an unverified address is not shown as yours
	}
	l, err := s.cfg.Store.SignIn(claims.Subject, claims.Name, email, s.cfg.Now())
	if err != nil {
		log.Printf("sign-in store: %v", err)
		s.failed(w, "Something went wrong on our side. Please try again later.", st.Return)
		return
	}
	sealed, err := s.cfg.Sealer.Seal("session", sessionTTL, session{Learner: l.ID, Generation: l.Generation})
	if err != nil {
		s.failed(w, "Something went wrong on our side. Please try again later.", st.Return)
		return
	}
	s.setCookie(w, s.sessionName(), sealed, s.base+"/", int(sessionTTL.Seconds()), http.SameSiteStrictMode)
	log.Printf("signed in: learner %s", l.ID[:12])
	// 303 to a page, which the browser fetches without the Strict cookie
	// (it is still the navigation that started at Google), so the page
	// itself is plain static HTML; its script asks /me same-origin, with it.
	http.Redirect(w, r, st.Return, http.StatusSeeOther)
}

// failed shows a short page with a way back. Everything in it is escaped.
func (s *Server) failed(w http.ResponseWriter, msg, back string) {
	w.Header().Set("Content-Type", "text/html; charset=utf-8")
	w.WriteHeader(http.StatusBadRequest)
	io.WriteString(w, `<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">`+
		`<meta name="viewport" content="width=device-width, initial-scale=1">`+
		`<title>Sign-in — 3VN Robotics</title><style>body{font:16px/1.5 system-ui,sans-serif;`+
		`max-width:34em;margin:15vh auto;padding:0 1em}</style></head><body>`+
		`<h1>Not signed in</h1><p>`+html.EscapeString(msg)+`</p><p><a href="`+
		html.EscapeString(back)+`">Back to the course</a></p></body></html>`)
}

// ---------------------------------------------------------------- the rest

// mutating checks what every state-changing request must carry.
func (s *Server) mutating(w http.ResponseWriter, r *http.Request) bool {
	if r.Header.Get("Origin") != s.origin || r.Header.Get(CSRFHeader) != "1" {
		writeJSON(w, http.StatusForbidden, map[string]string{"error": "cross-site request refused"})
		return false
	}
	return true
}

func (s *Server) signout(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodPost {
		writeJSON(w, http.StatusMethodNotAllowed, map[string]string{"error": "POST only"})
		return
	}
	if !s.mutating(w, r) {
		return
	}
	if l := s.current(w, r); l != nil {
		if err := s.cfg.Store.SignOut(l.ID); err != nil {
			log.Printf("sign-out: %v", err)
		}
	}
	s.clearSession(w)
	writeJSON(w, http.StatusOK, map[string]bool{"signedIn": false})
}

func (s *Server) me(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodGet {
		writeJSON(w, http.StatusMethodNotAllowed, map[string]string{"error": "GET only"})
		return
	}
	l := s.current(w, r)
	if l == nil {
		writeJSON(w, http.StatusOK, map[string]bool{"signedIn": false})
		return
	}
	writeJSON(w, http.StatusOK, map[string]any{"signedIn": true, "name": l.Name, "email": l.Email})
}

func (s *Server) progress(w http.ResponseWriter, r *http.Request) {
	switch r.Method {
	case http.MethodGet:
		l := s.current(w, r)
		if l == nil {
			writeJSON(w, http.StatusUnauthorized, map[string]string{"error": "not signed in"})
			return
		}
		writeJSON(w, http.StatusOK, map[string]any{"lessons": l.Progress})
	case http.MethodPut:
		if !s.mutating(w, r) {
			return
		}
		if !strings.HasPrefix(r.Header.Get("Content-Type"), "application/json") {
			writeJSON(w, http.StatusUnsupportedMediaType, map[string]string{"error": "JSON only"})
			return
		}
		l := s.current(w, r)
		if l == nil {
			writeJSON(w, http.StatusUnauthorized, map[string]string{"error": "not signed in"})
			return
		}
		var body struct {
			Lessons map[string][]int `json:"lessons"`
		}
		dec := json.NewDecoder(http.MaxBytesReader(w, r.Body, maxBody))
		dec.DisallowUnknownFields()
		if err := dec.Decode(&body); err != nil || len(body.Lessons) > store.MaxLessons {
			writeJSON(w, http.StatusBadRequest, map[string]string{"error": "malformed progress"})
			return
		}
		l, err := s.cfg.Store.SetProgress(l.ID, body.Lessons)
		if err != nil {
			log.Printf("progress: %v", err)
			writeJSON(w, http.StatusInternalServerError, map[string]string{"error": "not saved"})
			return
		}
		writeJSON(w, http.StatusOK, map[string]any{"lessons": l.Progress})
	default:
		writeJSON(w, http.StatusMethodNotAllowed, map[string]string{"error": "GET or PUT"})
	}
}

// account: DELETE removes the learner and everything kept about them.
func (s *Server) account(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodDelete {
		writeJSON(w, http.StatusMethodNotAllowed, map[string]string{"error": "DELETE only"})
		return
	}
	if !s.mutating(w, r) {
		return
	}
	l := s.current(w, r)
	if l == nil {
		writeJSON(w, http.StatusUnauthorized, map[string]string{"error": "not signed in"})
		return
	}
	if err := s.cfg.Store.Delete(l.ID); err != nil && !errors.Is(err, store.ErrNotFound) {
		log.Printf("delete: %v", err)
		writeJSON(w, http.StatusInternalServerError, map[string]string{"error": "not deleted"})
		return
	}
	s.clearSession(w)
	log.Printf("deleted: learner %s", l.ID[:12])
	writeJSON(w, http.StatusOK, map[string]bool{"deleted": true})
}

func writeJSON(w http.ResponseWriter, code int, body any) {
	w.Header().Set("Content-Type", "application/json")
	w.WriteHeader(code)
	_ = json.NewEncoder(w).Encode(body)
}
