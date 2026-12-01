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

// Command learner signs course learners in with Google and keeps the
// progress the lab records, so it follows them between devices.
//
// The course works without it: the site is static, progress lives in the
// browser, and the Sign in button only appears when this service answers.
// It refuses to start half-configured rather than run with a weak key or
// over plain HTTP in production.
package main

import (
	"context"
	"encoding/base64"
	"errors"
	"log"
	"net/http"
	"net/url"
	"os"
	"os/signal"
	"syscall"
	"time"

	"github.com/narsi97/3vn-robotics/vps/learner/internal/httpapi"
	"github.com/narsi97/3vn-robotics/vps/learner/internal/oidc"
	"github.com/narsi97/3vn-robotics/vps/learner/internal/signed"
	"github.com/narsi97/3vn-robotics/vps/learner/internal/store"
)

func env(key, fallback string) string {
	if v := os.Getenv(key); v != "" {
		return v
	}
	return fallback
}

func must(key string) string {
	v := os.Getenv(key)
	if v == "" {
		log.Fatalf("%s is required (see deploy/shared-vps/threevn-learner.env.example)", key)
	}
	return v
}

func key(name string) []byte {
	k, err := base64.StdEncoding.DecodeString(must(name))
	if err != nil || len(k) < signed.MinKeyLen {
		log.Fatalf("%s must be base64 of at least %d random bytes: openssl rand -base64 48", name, signed.MinKeyLen)
	}
	return k
}

func main() {
	public, err := url.Parse(must("LEARNER_PUBLIC_URL"))
	if err != nil || public.Host == "" || public.RawQuery != "" || public.Fragment != "" {
		log.Fatalf("LEARNER_PUBLIC_URL must be an absolute URL such as https://3vnsystems.com/robotics")
	}
	// Plain HTTP only when explicitly asked, for a laptop: over HTTP the
	// session cookie cannot be Secure, and production must never do that.
	if public.Scheme != "https" && os.Getenv("LEARNER_ALLOW_HTTP") != "1" {
		log.Fatalf("LEARNER_PUBLIC_URL must be https (LEARNER_ALLOW_HTTP=1 is for local testing only)")
	}

	sessionKey := key("LEARNER_SESSION_KEY")
	// A separate key names the learner files. It must never change: a new
	// one would orphan every learner's progress. The session key can be
	// rotated freely; that only signs everyone out.
	idKey := key("LEARNER_ID_KEY")

	sealer, err := signed.New(sessionKey)
	if err != nil {
		log.Fatal(err)
	}
	st, err := store.New(env("LEARNER_DATA_DIR", "/data"), idKey)
	if err != nil {
		log.Fatalf("data dir: %v", err)
	}
	provider := oidc.Google(must("GOOGLE_CLIENT_ID"), must("GOOGLE_CLIENT_SECRET"), httpapi.RedirectURL(public))

	srv := &http.Server{
		Addr: ":" + env("PORT", "8080"),
		Handler: httpapi.New(httpapi.Config{
			PublicURL:  public,
			Provider:   provider,
			Sealer:     sealer,
			Store:      st,
			TrustProxy: os.Getenv("LEARNER_TRUST_PROXY") == "1",
		}).Routes(),
		ReadHeaderTimeout: 5 * time.Second,
		ReadTimeout:       15 * time.Second,
		WriteTimeout:      20 * time.Second, // the callback waits on Google
		IdleTimeout:       60 * time.Second,
		MaxHeaderBytes:    16 << 10,
	}

	go func() {
		log.Printf("learner listening on %s for %s", srv.Addr, public)
		if err := srv.ListenAndServe(); err != nil && !errors.Is(err, http.ErrServerClosed) {
			log.Fatalf("listen: %v", err)
		}
	}()

	stop := make(chan os.Signal, 1)
	signal.Notify(stop, os.Interrupt, syscall.SIGTERM)
	<-stop
	ctx, cancel := context.WithTimeout(context.Background(), 10*time.Second)
	defer cancel()
	if err := srv.Shutdown(ctx); err != nil {
		log.Printf("shutdown: %v", err)
	}
	log.Println("stopped")
}
