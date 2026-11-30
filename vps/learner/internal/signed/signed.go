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

// Package signed seals small values into cookies: JSON, then an HMAC.
//
// Not encrypted. Nothing sealed here is secret from the browser holding
// it (a random state, a PKCE verifier that is only useful with the code
// Google sends to the same browser, an opaque user id); what matters is
// that the browser cannot forge or alter it. Every value carries a
// purpose and an expiry, and Open checks both, so a login cookie can
// never be replayed as a session or kept past its time.
package signed

import (
	"crypto/hmac"
	"crypto/sha256"
	"encoding/base64"
	"encoding/json"
	"errors"
	"strings"
	"time"
)

// MinKeyLen is the shortest key accepted: 256 bits, the HMAC's own size.
const MinKeyLen = 32

var (
	ErrInvalid = errors.New("signed: invalid value")
	ErrExpired = errors.New("signed: expired")
)

var b64 = base64.RawURLEncoding

// Sealer seals and opens values with one key.
type Sealer struct {
	key []byte
	now func() time.Time
}

// New returns a Sealer, or an error for a key too short to be safe.
func New(key []byte) (*Sealer, error) {
	if len(key) < MinKeyLen {
		return nil, errors.New("signed: key must be at least 32 bytes")
	}
	return &Sealer{key: append([]byte(nil), key...), now: time.Now}, nil
}

type envelope struct {
	Purpose string          `json:"p"`
	Expires int64           `json:"e"`
	Body    json.RawMessage `json:"b"`
}

// Seal returns body sealed for purpose, valid for ttl.
func (s *Sealer) Seal(purpose string, ttl time.Duration, body any) (string, error) {
	raw, err := json.Marshal(body)
	if err != nil {
		return "", err
	}
	env, err := json.Marshal(envelope{Purpose: purpose, Expires: s.now().Add(ttl).Unix(), Body: raw})
	if err != nil {
		return "", err
	}
	payload := b64.EncodeToString(env)
	return payload + "." + b64.EncodeToString(s.mac(payload)), nil
}

// Open checks value's MAC, purpose and expiry, then decodes it into out.
func (s *Sealer) Open(purpose, value string, out any) error {
	payload, sig, ok := strings.Cut(value, ".")
	if !ok || len(value) > 4096 {
		return ErrInvalid
	}
	given, err := b64.DecodeString(sig)
	if err != nil || !hmac.Equal(given, s.mac(payload)) {
		return ErrInvalid
	}
	raw, err := b64.DecodeString(payload)
	if err != nil {
		return ErrInvalid
	}
	var env envelope
	if err := json.Unmarshal(raw, &env); err != nil || env.Purpose != purpose {
		return ErrInvalid
	}
	if s.now().Unix() >= env.Expires {
		return ErrExpired
	}
	if err := json.Unmarshal(env.Body, out); err != nil {
		return ErrInvalid
	}
	return nil
}

func (s *Sealer) mac(payload string) []byte {
	m := hmac.New(sha256.New, s.key)
	m.Write([]byte(payload))
	return m.Sum(nil)
}
