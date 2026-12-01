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

package httpapi

import (
	"crypto"
	"crypto/rand"
	"crypto/rsa"
	"crypto/sha256"
	"encoding/base64"
	"encoding/json"
	"math/big"
	"net/http"
	"net/http/httptest"
	"net/url"
	"strings"
	"testing"
	"time"

	"github.com/narsi97/3vn-robotics/vps/learner/internal/oidc"
	"github.com/narsi97/3vn-robotics/vps/learner/internal/signed"
	"github.com/narsi97/3vn-robotics/vps/learner/internal/store"
)

const clientID = "test-client.apps.googleusercontent.com"

// fakeGoogle is an OpenID provider that signs real RS256 ID tokens. What
// it puts in the next token is set per test, to try each forgery.
type fakeGoogle struct {
	t      *testing.T
	key    *rsa.PrivateKey
	srv    *httptest.Server
	claims func(nonce string) map[string]any
	header map[string]any
	codes  map[string]string // code -> nonce, as Google would remember it
	verif  map[string]string // code -> PKCE challenge
}

func newFakeGoogle(t *testing.T) *fakeGoogle {
	key, err := rsa.GenerateKey(rand.Reader, 2048)
	if err != nil {
		t.Fatal(err)
	}
	g := &fakeGoogle{t: t, key: key, codes: map[string]string{}, verif: map[string]string{},
		header: map[string]any{"alg": "RS256", "kid": "k1", "typ": "JWT"}}
	g.claims = func(nonce string) map[string]any {
		return map[string]any{"iss": "https://accounts.google.com", "aud": clientID,
			"sub": "1234567890", "email": "learner@example.com", "email_verified": true,
			"name": "Ada Learner", "exp": time.Now().Add(time.Hour).Unix(),
			"iat": time.Now().Unix(), "nonce": nonce}
	}
	mux := http.NewServeMux()
	mux.HandleFunc("/certs", func(w http.ResponseWriter, r *http.Request) {
		b := func(x []byte) string { return base64.RawURLEncoding.EncodeToString(x) }
		json.NewEncoder(w).Encode(map[string]any{"keys": []map[string]string{{
			"kty": "RSA", "kid": "k1", "use": "sig", "alg": "RS256",
			"n": b(key.N.Bytes()), "e": b(big.NewInt(int64(key.E)).Bytes())}}})
	})
	mux.HandleFunc("/token", func(w http.ResponseWriter, r *http.Request) {
		r.ParseForm()
		code := r.PostForm.Get("code")
		nonce, ok := g.codes[code]
		if !ok || oidc.Challenge(r.PostForm.Get("code_verifier")) != g.verif[code] ||
			r.PostForm.Get("client_id") != clientID {
			w.WriteHeader(http.StatusBadRequest)
			return
		}
		delete(g.codes, code)
		json.NewEncoder(w).Encode(map[string]string{"id_token": g.sign(g.claims(nonce))})
	})
	g.srv = httptest.NewServer(mux)
	t.Cleanup(g.srv.Close)
	return g
}

func (g *fakeGoogle) sign(claims map[string]any) string {
	enc := func(v any) string {
		raw, _ := json.Marshal(v)
		return base64.RawURLEncoding.EncodeToString(raw)
	}
	head := enc(g.header) + "." + enc(claims)
	sum := sha256.Sum256([]byte(head))
	sig, err := rsa.SignPKCS1v15(rand.Reader, g.key, crypto.SHA256, sum[:])
	if err != nil {
		g.t.Fatal(err)
	}
	return head + "." + base64.RawURLEncoding.EncodeToString(sig)
}

// approve plays the learner at Google: takes the authorization URL the
// service redirected to and returns the callback URL Google would send
// the browser back to.
func (g *fakeGoogle) approve(t *testing.T, authURL string) url.Values {
	u, err := url.Parse(authURL)
	if err != nil {
		t.Fatal(err)
	}
	q := u.Query()
	if q.Get("code_challenge_method") != "S256" || q.Get("client_id") != clientID {
		t.Fatalf("authorization request lacks PKCE or client: %s", authURL)
	}
	code := oidc.Random(16)
	g.codes[code] = q.Get("nonce")
	g.verif[code] = q.Get("code_challenge")
	return url.Values{"code": {code}, "state": {q.Get("state")}}
}

type rig struct {
	srv    *Server
	h      http.Handler
	google *fakeGoogle
	store  *store.Store
}

func newRig(t *testing.T) *rig {
	g := newFakeGoogle(t)
	public, _ := url.Parse("https://course.test/robotics")
	sealer, _ := signed.New([]byte(strings.Repeat("k", 32)))
	st, err := store.New(t.TempDir(), []byte(strings.Repeat("i", 32)))
	if err != nil {
		t.Fatal(err)
	}
	p := oidc.Google(clientID, "secret", RedirectURL(public))
	p.AuthURL, p.TokenURL, p.JWKSURL = g.srv.URL+"/auth", g.srv.URL+"/token", g.srv.URL+"/certs"
	s := New(Config{PublicURL: public, Provider: p, Sealer: sealer, Store: st})
	return &rig{srv: s, h: s.Routes(), google: g, store: st}
}

func (r *rig) do(req *http.Request, cookies ...*http.Cookie) *httptest.ResponseRecorder {
	for _, c := range cookies {
		req.AddCookie(c)
	}
	rec := httptest.NewRecorder()
	r.h.ServeHTTP(rec, req)
	return rec
}

func cookie(rec *httptest.ResponseRecorder, name string) *http.Cookie {
	for _, c := range rec.Result().Cookies() {
		if c.Name == name && c.MaxAge >= 0 && c.Value != "" {
			return c
		}
	}
	return nil
}

// signIn runs the whole flow and returns the session cookie.
func (r *rig) signIn(t *testing.T, ret string) (*http.Cookie, *httptest.ResponseRecorder) {
	start := r.do(httptest.NewRequest("GET", "/auth/google/start?return="+url.QueryEscape(ret), nil))
	if start.Code != http.StatusFound {
		t.Fatalf("start: %d", start.Code)
	}
	login := cookie(start, loginCookie)
	if login == nil || !login.HttpOnly || !login.Secure || login.SameSite != http.SameSiteLaxMode {
		t.Fatalf("login cookie not HttpOnly/Secure/Lax: %+v", login)
	}
	back := r.google.approve(t, start.Header().Get("Location"))
	cb := r.do(httptest.NewRequest("GET", "/auth/google/callback?"+back.Encode(), nil), login)
	return cookie(cb, "__Secure-3vn-session"), cb
}

func mutate(method, path, body string) *http.Request {
	req := httptest.NewRequest(method, path, strings.NewReader(body))
	req.Header.Set("Origin", "https://course.test")
	req.Header.Set(CSRFHeader, "1")
	req.Header.Set("Content-Type", "application/json")
	return req
}

func TestSignInSavesProgressAndSignsOutEverywhere(t *testing.T) {
	r := newRig(t)
	sess, cb := r.signIn(t, "/robotics/robotics-software-engineering/lesson-drive-it.html")
	if cb.Code != http.StatusSeeOther || sess == nil {
		t.Fatalf("callback: %d %s", cb.Code, cb.Body)
	}
	if got := cb.Header().Get("Location"); got != "/robotics/robotics-software-engineering/lesson-drive-it.html" {
		t.Fatalf("returned to %q", got)
	}
	if !sess.HttpOnly || !sess.Secure || sess.SameSite != http.SameSiteStrictMode || sess.Path != "/robotics/" {
		t.Fatalf("session cookie too loose: %+v", sess)
	}

	me := r.do(httptest.NewRequest("GET", "/me", nil), sess)
	if !strings.Contains(me.Body.String(), `"signedIn":true`) || !strings.Contains(me.Body.String(), "Ada Learner") {
		t.Fatalf("me: %s", me.Body)
	}

	put := r.do(mutate("PUT", "/progress", `{"lessons":{"drive-it":[2,0,0,999,-1],"Bad/Id":[1]}}`), sess)
	if put.Code != http.StatusOK || !strings.Contains(put.Body.String(), `"drive-it":[0,2]`) ||
		strings.Contains(put.Body.String(), "Bad") {
		t.Fatalf("progress not cleaned: %d %s", put.Code, put.Body)
	}
	get := r.do(httptest.NewRequest("GET", "/progress", nil), sess)
	if !strings.Contains(get.Body.String(), `"drive-it":[0,2]`) {
		t.Fatalf("progress not kept: %s", get.Body)
	}

	// Sign out, then the old cookie (as if copied from another device)
	// must no longer work.
	out := r.do(mutate("POST", "/auth/signout", ""), sess)
	if out.Code != http.StatusOK {
		t.Fatalf("signout: %d", out.Code)
	}
	if again := r.do(httptest.NewRequest("GET", "/me", nil), sess); !strings.Contains(again.Body.String(), `"signedIn":false`) {
		t.Fatalf("old session survived sign-out: %s", again.Body)
	}
	// Progress is still there for the next sign-in.
	sess2, _ := r.signIn(t, "")
	if get := r.do(httptest.NewRequest("GET", "/progress", nil), sess2); !strings.Contains(get.Body.String(), `"drive-it":[0,2]`) {
		t.Fatalf("progress lost across sign-in: %s", get.Body)
	}
}

func TestCrossSiteWritesAreRefused(t *testing.T) {
	r := newRig(t)
	sess, _ := r.signIn(t, "")
	cases := map[string]func(*http.Request){
		"no header":    func(q *http.Request) { q.Header.Del(CSRFHeader) },
		"other origin": func(q *http.Request) { q.Header.Set("Origin", "https://evil.test") },
		"no origin":    func(q *http.Request) { q.Header.Del("Origin") },
	}
	for name, spoil := range cases {
		for _, req := range []*http.Request{
			mutate("PUT", "/progress", `{"lessons":{"drive-it":[1]}}`),
			mutate("POST", "/auth/signout", ""),
			mutate("DELETE", "/account", ""),
		} {
			spoil(req)
			if rec := r.do(req, sess); rec.Code != http.StatusForbidden {
				t.Errorf("%s %s %s: got %d, want 403", name, req.Method, req.URL.Path, rec.Code)
			}
		}
	}
	form := mutate("PUT", "/progress", `{"lessons":{}}`)
	form.Header.Set("Content-Type", "text/plain")
	if rec := r.do(form, sess); rec.Code != http.StatusUnsupportedMediaType {
		t.Errorf("text/plain body accepted: %d", rec.Code)
	}
}

func TestReturnAddressStaysInTheCourse(t *testing.T) {
	r := newRig(t)
	for _, bad := range []string{"https://evil.test/", "//evil.test/x", "/\\evil.test", "/other-product/",
		"/robotics/api/me", "javascript:alert(1)", "/robotics/../admin", "/robotics/a\r\nSet-Cookie: x"} {
		if got := r.srv.safeReturn(bad); got != "/robotics/" {
			t.Errorf("safeReturn(%q) = %q, want the course's front page", bad, got)
		}
	}
	if got := r.srv.safeReturn("/robotics/lab.html?task=drive-it"); got != "/robotics/lab.html?task=drive-it" {
		t.Errorf("a good return was rewritten: %q", got)
	}
}

func TestForgedSignInsAreRefused(t *testing.T) {
	cases := map[string]func(g *fakeGoogle){
		"wrong audience": func(g *fakeGoogle) {
			base := g.claims
			g.claims = func(n string) map[string]any { c := base(n); c["aud"] = "someone-else"; return c }
		},
		"wrong issuer": func(g *fakeGoogle) {
			base := g.claims
			g.claims = func(n string) map[string]any { c := base(n); c["iss"] = "https://evil.test"; return c }
		},
		"replayed nonce": func(g *fakeGoogle) {
			base := g.claims
			g.claims = func(n string) map[string]any { c := base(n); c["nonce"] = "old"; return c }
		},
		"expired": func(g *fakeGoogle) {
			base := g.claims
			g.claims = func(n string) map[string]any {
				c := base(n)
				c["exp"] = time.Now().Add(-time.Hour).Unix()
				return c
			}
		},
		"alg none":    func(g *fakeGoogle) { g.header["alg"] = "none" },
		"unknown key": func(g *fakeGoogle) { g.header["kid"] = "k9" },
	}
	for name, spoil := range cases {
		t.Run(name, func(t *testing.T) {
			r := newRig(t)
			spoil(r.google)
			sess, cb := r.signIn(t, "")
			if sess != nil || cb.Code != http.StatusBadRequest {
				t.Fatalf("forged sign-in accepted: %d", cb.Code)
			}
		})
	}
}

func TestCallbackNeedsItsOwnLoginCookie(t *testing.T) {
	r := newRig(t)
	start := r.do(httptest.NewRequest("GET", "/auth/google/start", nil))
	back := r.google.approve(t, start.Header().Get("Location"))
	// No cookie: a callback link sent to someone else's browser.
	if cb := r.do(httptest.NewRequest("GET", "/auth/google/callback?"+back.Encode(), nil)); cookie(cb, "__Secure-3vn-session") != nil {
		t.Fatal("signed in without the login cookie")
	}
	// The right cookie, a different state.
	start2 := r.do(httptest.NewRequest("GET", "/auth/google/start", nil))
	back2 := r.google.approve(t, start2.Header().Get("Location"))
	back2.Set("state", "tampered")
	if cb := r.do(httptest.NewRequest("GET", "/auth/google/callback?"+back2.Encode(), nil), cookie(start2, loginCookie)); cookie(cb, "__Secure-3vn-session") != nil {
		t.Fatal("signed in with a mismatched state")
	}
}

func TestDeleteRemovesEverything(t *testing.T) {
	r := newRig(t)
	sess, _ := r.signIn(t, "")
	r.do(mutate("PUT", "/progress", `{"lessons":{"drive-it":[1]}}`), sess)
	if rec := r.do(mutate("DELETE", "/account", ""), sess); rec.Code != http.StatusOK {
		t.Fatalf("delete: %d %s", rec.Code, rec.Body)
	}
	if _, err := r.store.Get(r.store.IDFor("1234567890")); err != store.ErrNotFound {
		t.Fatalf("learner file still there: %v", err)
	}
	if me := r.do(httptest.NewRequest("GET", "/me", nil), sess); !strings.Contains(me.Body.String(), `"signedIn":false`) {
		t.Fatalf("deleted learner still signed in: %s", me.Body)
	}
}

func TestOversizedAndMalformedBodies(t *testing.T) {
	r := newRig(t)
	sess, _ := r.signIn(t, "")
	big := `{"lessons":{"a":[` + strings.Repeat("1,", 40000) + `1]}}`
	for name, body := range map[string]string{"too big": big, "not json": "{", "unknown field": `{"admin":true}`} {
		if rec := r.do(mutate("PUT", "/progress", body), sess); rec.Code != http.StatusBadRequest {
			t.Errorf("%s: got %d", name, rec.Code)
		}
	}
}

func TestRateLimit(t *testing.T) {
	r := newRig(t)
	limited := 0
	for i := 0; i < 40; i++ {
		if rec := r.do(httptest.NewRequest("GET", "/auth/google/start", nil)); rec.Code == http.StatusTooManyRequests {
			limited++
		}
	}
	if limited == 0 {
		t.Fatal("40 sign-in starts in a row were never limited")
	}
}

func TestHeaders(t *testing.T) {
	r := newRig(t)
	rec := r.do(httptest.NewRequest("GET", "/me", nil))
	for k, want := range map[string]string{"X-Frame-Options": "DENY", "X-Content-Type-Options": "nosniff",
		"Cache-Control": "no-store", "Referrer-Policy": "no-referrer"} {
		if got := rec.Header().Get(k); got != want {
			t.Errorf("%s = %q, want %q", k, got, want)
		}
	}
}
