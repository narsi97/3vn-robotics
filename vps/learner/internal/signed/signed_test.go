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

package signed

import (
	"strings"
	"testing"
	"time"
)

func TestSealOpen(t *testing.T) {
	s, _ := New([]byte(strings.Repeat("x", 32)))
	v, err := s.Seal("session", time.Hour, map[string]string{"u": "abc"})
	if err != nil {
		t.Fatal(err)
	}
	var out map[string]string
	if err := s.Open("session", v, &out); err != nil || out["u"] != "abc" {
		t.Fatalf("round trip: %v %v", err, out)
	}
	if err := s.Open("login", v, &out); err != ErrInvalid {
		t.Errorf("opened for the wrong purpose: %v", err)
	}
	tampered := "A" + v[1:]
	if err := s.Open("session", tampered, &out); err != ErrInvalid {
		t.Errorf("tampered value opened: %v", err)
	}
	other, _ := New([]byte(strings.Repeat("y", 32)))
	if err := other.Open("session", v, &out); err != ErrInvalid {
		t.Errorf("opened with another key: %v", err)
	}
	s.now = func() time.Time { return time.Now().Add(2 * time.Hour) }
	if err := s.Open("session", v, &out); err != ErrExpired {
		t.Errorf("expired value opened: %v", err)
	}
}

func TestShortKeyRefused(t *testing.T) {
	if _, err := New([]byte("short")); err == nil {
		t.Fatal("a 5-byte key was accepted")
	}
}
