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

// Package store keeps learners and their progress: one small JSON file
// per learner, written atomically.
//
// A file per learner rather than a database, on a 1 vCPU / 2 GB box shared
// with ten other products: a learner's whole record is a few kilobytes,
// read once per page and written when a lab task is ticked. No server to
// run, no driver to vendor, and a backup is copying a directory.
//
// Files are named by an opaque id, a keyed hash of Google's subject, so a
// directory listing says nothing about who the learners are, and a path
// can never be built from anything the browser sends.
package store

import (
	"crypto/hmac"
	"crypto/sha256"
	"encoding/hex"
	"encoding/json"
	"errors"
	"os"
	"path/filepath"
	"regexp"
	"sync"
	"time"
)

// Limits on what a learner's progress may hold. The course has 46 lessons
// with at most a dozen tasks each; these leave room to grow and none to
// fill a disk.
const (
	MaxLessons = 400
	MaxTasks   = 64
)

var (
	ErrNotFound = errors.New("store: no such learner")
	idPattern   = regexp.MustCompile(`^[0-9a-f]{64}$`)
	// LessonID is what a lesson id may look like: the YAML's own ids.
	LessonID = regexp.MustCompile(`^[a-z0-9][a-z0-9-]{0,63}$`)
)

// Learner is one learner's record.
type Learner struct {
	ID       string    `json:"id"`
	Name     string    `json:"name"`
	Email    string    `json:"email"`
	Created  time.Time `json:"created"`
	LastSeen time.Time `json:"last_seen"`
	// Generation is bumped by signing out, which ends every session
	// sealed under an older one: "sign out" means everywhere.
	Generation int              `json:"generation"`
	Progress   map[string][]int `json:"progress"`
}

// Store is the directory of learner files.
type Store struct {
	dir string
	key []byte
	mu  sync.Mutex // one writer at a time; the traffic does not need more
}

// New opens (and creates) dir. key derives ids from subjects.
func New(dir string, key []byte) (*Store, error) {
	if err := os.MkdirAll(dir, 0o700); err != nil {
		return nil, err
	}
	return &Store{dir: dir, key: key}, nil
}

// IDFor is the opaque id of a Google subject.
func (s *Store) IDFor(subject string) string {
	m := hmac.New(sha256.New, s.key)
	m.Write([]byte("learner-id:" + subject))
	return hex.EncodeToString(m.Sum(nil))
}

func (s *Store) path(id string) (string, error) {
	if !idPattern.MatchString(id) {
		return "", ErrNotFound
	}
	return filepath.Join(s.dir, id+".json"), nil
}

// Get returns a learner by id.
func (s *Store) Get(id string) (*Learner, error) {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.get(id)
}

func (s *Store) get(id string) (*Learner, error) {
	p, err := s.path(id)
	if err != nil {
		return nil, err
	}
	raw, err := os.ReadFile(p)
	if errors.Is(err, os.ErrNotExist) {
		return nil, ErrNotFound
	}
	if err != nil {
		return nil, err
	}
	var l Learner
	if err := json.Unmarshal(raw, &l); err != nil {
		return nil, err
	}
	if l.Progress == nil {
		l.Progress = map[string][]int{}
	}
	return &l, nil
}

func (s *Store) put(l *Learner) error {
	p, err := s.path(l.ID)
	if err != nil {
		return err
	}
	raw, err := json.Marshal(l)
	if err != nil {
		return err
	}
	// Write beside, then rename: a crash mid-write leaves the old file,
	// never half of a new one.
	tmp, err := os.CreateTemp(s.dir, ".tmp-*")
	if err != nil {
		return err
	}
	defer os.Remove(tmp.Name())
	if _, err := tmp.Write(raw); err != nil {
		tmp.Close()
		return err
	}
	if err := tmp.Sync(); err != nil {
		tmp.Close()
		return err
	}
	if err := tmp.Close(); err != nil {
		return err
	}
	return os.Rename(tmp.Name(), p)
}

// SignIn records a sign-in: the learner is created on the first one.
func (s *Store) SignIn(subject, name, email string, now time.Time) (*Learner, error) {
	s.mu.Lock()
	defer s.mu.Unlock()
	id := s.IDFor(subject)
	l, err := s.get(id)
	if errors.Is(err, ErrNotFound) {
		l = &Learner{ID: id, Created: now, Progress: map[string][]int{}}
	} else if err != nil {
		return nil, err
	}
	l.Name, l.Email, l.LastSeen = clip(name, 120), clip(email, 254), now
	return l, s.put(l)
}

// SignOut ends every session the learner has.
func (s *Store) SignOut(id string) error {
	s.mu.Lock()
	defer s.mu.Unlock()
	l, err := s.get(id)
	if err != nil {
		return err
	}
	l.Generation++
	return s.put(l)
}

// SetProgress replaces the progress of the lessons given; others stay.
// Invalid entries are dropped, not stored.
func (s *Store) SetProgress(id string, lessons map[string][]int) (*Learner, error) {
	s.mu.Lock()
	defer s.mu.Unlock()
	l, err := s.get(id)
	if err != nil {
		return nil, err
	}
	for lesson, tasks := range lessons {
		if !LessonID.MatchString(lesson) {
			continue
		}
		clean := Clean(tasks)
		if len(clean) == 0 {
			delete(l.Progress, lesson)
			continue
		}
		if _, have := l.Progress[lesson]; !have && len(l.Progress) >= MaxLessons {
			continue
		}
		l.Progress[lesson] = clean
	}
	return l, s.put(l)
}

// Delete removes a learner and everything kept about them.
func (s *Store) Delete(id string) error {
	s.mu.Lock()
	defer s.mu.Unlock()
	p, err := s.path(id)
	if err != nil {
		return err
	}
	if err := os.Remove(p); err != nil && !errors.Is(err, os.ErrNotExist) {
		return err
	}
	return nil
}

// Clean keeps task indices in range, once each, in order.
func Clean(tasks []int) []int {
	seen := map[int]bool{}
	var out []int
	for _, t := range tasks {
		if t >= 0 && t < MaxTasks && !seen[t] {
			seen[t] = true
			out = append(out, t)
		}
	}
	for i := 1; i < len(out); i++ { // tiny lists: insertion sort
		for j := i; j > 0 && out[j] < out[j-1]; j-- {
			out[j], out[j-1] = out[j-1], out[j]
		}
	}
	return out
}

func clip(s string, n int) string {
	r := []rune(s)
	if len(r) > n {
		r = r[:n]
	}
	return string(r)
}
