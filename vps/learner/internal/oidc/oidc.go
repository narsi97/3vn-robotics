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

// Package oidc signs a learner in with Google: OpenID Connect's
// authorization-code flow with PKCE, standard library only.
//
// The ID token arrives straight from Google's token endpoint over TLS,
// which OpenID Connect says is enough to trust it. Its signature is
// checked against Google's published keys anyway, along with issuer,
// audience, expiry and nonce: one more layer that has to fail before a
// forged sign-in gets through, and it costs one cached fetch an hour.
package oidc

import (
	"context"
	"crypto"
	"crypto/rand"
	"crypto/rsa"
	"crypto/sha256"
	"encoding/base64"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"math/big"
	"net/http"
	"net/url"
	"strings"
	"sync"
	"time"
)

// Provider is an OpenID provider's endpoints and this client's identity.
type Provider struct {
	AuthURL      string
	TokenURL     string
	JWKSURL      string
	Issuers      []string // Google issues as either of two spellings
	ClientID     string
	ClientSecret string
	RedirectURL  string
	HTTP         *http.Client
	Now          func() time.Time

	mu      sync.Mutex
	keys    map[string]*rsa.PublicKey
	fetched time.Time
}

// Google returns the provider for Google accounts.
func Google(clientID, clientSecret, redirectURL string) *Provider {
	return &Provider{
		AuthURL:      "https://accounts.google.com/o/oauth2/v2/auth",
		TokenURL:     "https://oauth2.googleapis.com/token",
		JWKSURL:      "https://www.googleapis.com/oauth2/v3/certs",
		Issuers:      []string{"https://accounts.google.com", "accounts.google.com"},
		ClientID:     clientID,
		ClientSecret: clientSecret,
		RedirectURL:  redirectURL,
	}
}

func (p *Provider) client() *http.Client {
	if p.HTTP != nil {
		return p.HTTP
	}
	return &http.Client{Timeout: 10 * time.Second}
}

func (p *Provider) now() time.Time {
	if p.Now != nil {
		return p.Now()
	}
	return time.Now()
}

// Random returns n random bytes, URL-safe base64: states, nonces, verifiers.
func Random(n int) string {
	b := make([]byte, n)
	if _, err := rand.Read(b); err != nil {
		panic("oidc: no randomness: " + err.Error()) // nothing safe to do without it
	}
	return base64.RawURLEncoding.EncodeToString(b)
}

// Challenge is PKCE's S256 challenge for a verifier.
func Challenge(verifier string) string {
	sum := sha256.Sum256([]byte(verifier))
	return base64.RawURLEncoding.EncodeToString(sum[:])
}

// AuthCodeURL is where the browser goes to sign in. Only the scopes the
// course needs: who you are, and an email to show you which account you
// used. Nothing that reaches into the account.
func (p *Provider) AuthCodeURL(state, nonce, verifier string) string {
	q := url.Values{
		"client_id":             {p.ClientID},
		"redirect_uri":          {p.RedirectURL},
		"response_type":         {"code"},
		"scope":                 {"openid email profile"},
		"state":                 {state},
		"nonce":                 {nonce},
		"code_challenge":        {Challenge(verifier)},
		"code_challenge_method": {"S256"},
		"prompt":                {"select_account"},
	}
	return p.AuthURL + "?" + q.Encode()
}

// Claims are the parts of an ID token the course uses.
type Claims struct {
	Subject       string `json:"sub"`
	Email         string `json:"email"`
	EmailVerified bool   `json:"email_verified"`
	Name          string `json:"name"`
	Issuer        string `json:"iss"`
	Audience      any    `json:"aud"` // a string, or a list of them
	Expires       int64  `json:"exp"`
	IssuedAt      int64  `json:"iat"`
	Nonce         string `json:"nonce"`
}

// Exchange trades an authorization code for verified claims.
func (p *Provider) Exchange(ctx context.Context, code, verifier, nonce string) (*Claims, error) {
	form := url.Values{
		"grant_type":    {"authorization_code"},
		"code":          {code},
		"redirect_uri":  {p.RedirectURL},
		"client_id":     {p.ClientID},
		"client_secret": {p.ClientSecret},
		"code_verifier": {verifier},
	}
	req, err := http.NewRequestWithContext(ctx, http.MethodPost, p.TokenURL, strings.NewReader(form.Encode()))
	if err != nil {
		return nil, err
	}
	req.Header.Set("Content-Type", "application/x-www-form-urlencoded")
	req.Header.Set("Accept", "application/json")
	resp, err := p.client().Do(req)
	if err != nil {
		return nil, fmt.Errorf("token endpoint: %w", err)
	}
	defer resp.Body.Close()
	body, err := io.ReadAll(io.LimitReader(resp.Body, 64<<10))
	if err != nil {
		return nil, err
	}
	if resp.StatusCode != http.StatusOK {
		// The body can echo the code; log the status only.
		return nil, fmt.Errorf("token endpoint: HTTP %d", resp.StatusCode)
	}
	var tok struct {
		IDToken string `json:"id_token"`
	}
	if err := json.Unmarshal(body, &tok); err != nil || tok.IDToken == "" {
		return nil, errors.New("token endpoint: no id_token")
	}
	return p.Verify(ctx, tok.IDToken, nonce)
}

// Verify checks an ID token's signature and claims.
func (p *Provider) Verify(ctx context.Context, token, nonce string) (*Claims, error) {
	parts := strings.Split(token, ".")
	if len(parts) != 3 {
		return nil, errors.New("id_token: not a JWT")
	}
	rawHeader, err := base64.RawURLEncoding.DecodeString(parts[0])
	if err != nil {
		return nil, errors.New("id_token: bad header")
	}
	var header struct {
		Alg string `json:"alg"`
		Kid string `json:"kid"`
	}
	if err := json.Unmarshal(rawHeader, &header); err != nil {
		return nil, errors.New("id_token: bad header")
	}
	// RS256 and nothing else: accepting the token's own choice of
	// algorithm is how "alg: none" and HMAC-with-the-public-key forgeries
	// work.
	if header.Alg != "RS256" {
		return nil, fmt.Errorf("id_token: algorithm %q refused", header.Alg)
	}
	key, err := p.key(ctx, header.Kid)
	if err != nil {
		return nil, err
	}
	sig, err := base64.RawURLEncoding.DecodeString(parts[2])
	if err != nil {
		return nil, errors.New("id_token: bad signature encoding")
	}
	digest := sha256.Sum256([]byte(parts[0] + "." + parts[1]))
	if err := rsa.VerifyPKCS1v15(key, crypto.SHA256, digest[:], sig); err != nil {
		return nil, errors.New("id_token: signature does not verify")
	}
	rawClaims, err := base64.RawURLEncoding.DecodeString(parts[1])
	if err != nil {
		return nil, errors.New("id_token: bad claims")
	}
	var c Claims
	if err := json.Unmarshal(rawClaims, &c); err != nil {
		return nil, errors.New("id_token: bad claims")
	}
	if !contains(p.Issuers, c.Issuer) {
		return nil, errors.New("id_token: wrong issuer")
	}
	if !audienceHas(c.Audience, p.ClientID) {
		return nil, errors.New("id_token: wrong audience")
	}
	now := p.now().Unix()
	const skew = 60 // seconds of clock difference tolerated
	if c.Expires == 0 || now > c.Expires+skew {
		return nil, errors.New("id_token: expired")
	}
	if c.IssuedAt > now+skew {
		return nil, errors.New("id_token: issued in the future")
	}
	if nonce == "" || c.Nonce != nonce {
		return nil, errors.New("id_token: nonce mismatch")
	}
	if c.Subject == "" {
		return nil, errors.New("id_token: no subject")
	}
	return &c, nil
}

// key returns the signing key with this id, refetching the key set when
// it is an hour old or the id is new (Google rotates its keys).
func (p *Provider) key(ctx context.Context, kid string) (*rsa.PublicKey, error) {
	p.mu.Lock()
	defer p.mu.Unlock()
	if k, ok := p.keys[kid]; ok && p.now().Sub(p.fetched) < time.Hour {
		return k, nil
	}
	// At most one refetch a minute, so a stream of tokens with made-up
	// key ids cannot turn this service into a load generator.
	if p.now().Sub(p.fetched) > time.Minute || p.keys == nil {
		if err := p.fetchKeys(ctx); err != nil {
			return nil, err
		}
	}
	if k, ok := p.keys[kid]; ok {
		return k, nil
	}
	return nil, errors.New("id_token: unknown signing key")
}

func (p *Provider) fetchKeys(ctx context.Context) error {
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, p.JWKSURL, nil)
	if err != nil {
		return err
	}
	resp, err := p.client().Do(req)
	if err != nil {
		return fmt.Errorf("jwks: %w", err)
	}
	defer resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		return fmt.Errorf("jwks: HTTP %d", resp.StatusCode)
	}
	var set struct {
		Keys []struct {
			Kty, Kid, N, E, Alg, Use string
		} `json:"keys"`
	}
	if err := json.NewDecoder(io.LimitReader(resp.Body, 256<<10)).Decode(&set); err != nil {
		return fmt.Errorf("jwks: %w", err)
	}
	keys := map[string]*rsa.PublicKey{}
	for _, k := range set.Keys {
		if k.Kty != "RSA" || (k.Use != "" && k.Use != "sig") {
			continue
		}
		n, err1 := base64.RawURLEncoding.DecodeString(k.N)
		e, err2 := base64.RawURLEncoding.DecodeString(k.E)
		if err1 != nil || err2 != nil || len(e) > 4 {
			continue
		}
		exp := int(new(big.Int).SetBytes(e).Int64())
		pub := &rsa.PublicKey{N: new(big.Int).SetBytes(n), E: exp}
		if pub.N.BitLen() < 2048 || exp < 3 {
			continue
		}
		keys[k.Kid] = pub
	}
	if len(keys) == 0 {
		return errors.New("jwks: no usable keys")
	}
	p.keys, p.fetched = keys, p.now()
	return nil
}

func contains(list []string, s string) bool {
	for _, v := range list {
		if v == s {
			return true
		}
	}
	return false
}

func audienceHas(aud any, id string) bool {
	switch v := aud.(type) {
	case string:
		return v == id
	case []any:
		for _, a := range v {
			if s, ok := a.(string); ok && s == id {
				return true
			}
		}
	}
	return false
}
