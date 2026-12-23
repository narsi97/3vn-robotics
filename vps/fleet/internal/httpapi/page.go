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

import _ "embed"

// The look: the 3VN Robotics design tokens and the site's shell (the
// header, the footer, the status chips). They are copies of the course
// component's files, because this service is built from vps/fleet alone;
// `make boundary-check` fails when one drifts from its source
// (components.yaml: copies). The mark in the header is held the same way.

//go:embed static/tokens.css
var tokensCSS string

//go:embed static/shell.css
var shellCSS string

// fleetCSS is what this page adds to them. Light or dark follows the
// system setting: the tokens see to it.
const fleetCSS = `
*{box-sizing:border-box}
body{margin:0;background:var(--3vn-background);color:var(--3vn-text);
     font:15px/1.5 var(--3vn-font-sans)}
main,footer.site{max-width:1040px;margin-left:auto;margin-right:auto;
                 padding-left:20px;padding-right:20px}
header.site{margin-bottom:28px}
.sub{margin:0 0 20px;color:var(--3vn-subtitle)}
.card{margin:0 0 14px;padding:16px 20px;background:var(--3vn-surface);
      border:1px solid var(--3vn-border);border-radius:var(--3vn-radius-md)}
.head{display:flex;align-items:center;gap:6px 10px;flex-wrap:wrap;margin:0 0 14px}
.id{margin:0 4px 0 0;font:600 19px/1.3 var(--3vn-font-mono);overflow-wrap:anywhere}
.head .state-chip{align-self:center}
.target{color:var(--3vn-label);background:var(--3vn-muted)}
.facts{display:grid;grid-template-columns:repeat(auto-fill,minmax(min(150px,44%),1fr));
       gap:12px 20px;margin:0}
.facts dt{color:var(--3vn-subtitle);font-size:13px;line-height:18px}
.facts dd{margin:0;font:14px/20px var(--3vn-font-mono);overflow-wrap:anywhere;
          font-variant-numeric:tabular-nums}
.facts .bad{color:var(--3vn-error)}
.facts .warn{color:var(--3vn-warning)}
.reasons{margin:16px 0 0;padding:10px 14px 10px 32px;border-radius:10px;
         background:var(--3vn-error-bg)}
.reasons li::marker{color:var(--3vn-error)}
.empty{padding:40px 20px;text-align:center}
.empty p{margin:0}
.empty p+p{margin-top:4px;color:var(--3vn-subtitle);font-size:13px}
footer.site{margin-top:36px;padding-bottom:40px}
`

// fleetHTML is the whole page. No framework, no CDN, no build step.
//
// It is server-rendered and refreshes itself, rather than fetching JSON,
// so it satisfies the shared Caddy's `connect-src 'self'` with nothing to
// configure — the same reasoning that made the robot's own dashboard use
// SSE instead of a WebSocket.
const fleetHTML = `<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="robots" content="noindex, nofollow">
<meta http-equiv="refresh" content="10">
<title>3VN Fleet</title>
<style>{{.Style}}</style>
</head>
<body>
<header class="site"><div class="shell-row solo">
  <div class="brand"><a href="{{.BasePath}}/"><svg viewBox="0 0 260 290" aria-hidden="true"><g fill="none" stroke-width="23" stroke-linecap="round" stroke-linejoin="round"><path stroke="#2563eb" d="M23,25 C23.0,28.3 22.3,38.3 23,45 C23.7,51.7 25.3,58.3 27,65 C28.7,71.7 30.3,78.3 33,85 C35.7,91.7 39.2,98.3 43,105 C46.8,111.7 51.3,118.3 56,125 C60.7,131.7 66.0,138.3 71,145 C76.0,151.7 81.3,158.3 86,165 C90.7,171.7 94.8,178.3 99,185 C103.2,191.7 107.7,198.3 111,205 C114.3,211.7 116.7,218.7 119,225 C121.3,231.3 124.0,240.0 125,243"/><path stroke="#14b8a6" d="M234,25 C233.8,28.3 233.5,38.3 233,45 C232.5,51.7 232.5,58.3 231,65 C229.5,71.7 226.8,78.3 224,85 C221.2,91.7 217.8,98.3 214,105 C210.2,111.7 205.5,118.3 201,125 C196.5,131.7 192.0,138.3 187,145 C182.0,151.7 175.3,158.3 171,165 C166.7,171.7 164.2,178.3 161,185 C157.8,191.7 155.3,198.3 152,205 C148.7,211.7 144.2,218.7 141,225 C137.8,231.3 134.3,240.0 133,243"/><path stroke="#7c3aed" d="M129,15 C128.0,18.3 124.8,28.3 123,35 C121.2,41.7 118.8,48.3 118,55 C117.2,61.7 117.5,68.3 118,75 C118.5,81.7 119.5,88.3 121,95 C122.5,101.7 125.0,108.3 127,115 C129.0,121.7 131.3,128.3 133,135 C134.7,141.7 136.0,148.3 137,155 C138.0,161.7 138.7,168.3 139,175 C139.3,181.7 139.3,188.3 139,195 C138.7,201.7 138.0,208.3 137,215 C136.0,221.7 134.3,229.7 133,235 C131.7,240.3 129.7,245.0 129,247"/></g><circle class="mark-dot" cx="128.5" cy="254" r="18.5"/></svg>3VN Robotics</a><h1 class="screen">Fleet</h1></div>
</div></header>
<main>
  <p class="sub">Robots report in. This page never reaches out to them.</p>

  {{if not .Robots}}
  <div class="card empty">
    <p>No robot has reported yet.</p>
    <p>Set THREEVN_FLEET_URL and THREEVN_FLEET_TOKEN on a robot to enrol it.</p>
  </div>
  {{end}}

  {{range .Robots}}
  <section class="card">
    <div class="head">
      <h2 class="id">{{.RobotID}}</h2>
      {{if .Stale}}
        <span class="state-chip" data-tone="bad">no contact</span>
      {{else if .Ready}}
        <span class="state-chip" data-tone="ok">ready</span>
      {{else}}
        <span class="state-chip" data-tone="bad">not ready</span>
      {{end}}
      <span class="state-chip target">{{if .HardwareTarget}}{{.HardwareTarget}}{{else}}unknown{{end}}</span>
    </div>
    <dl class="facts">
      <div><dt>last report</dt>
           <dd{{if .Stale}} class="bad"{{end}}>{{printf "%.0f" .AgeSeconds}}s ago</dd></div>
      <div><dt>software</dt><dd>{{.SoftwareVersion}}</dd></div>
      <div><dt>firmware</dt>
           <dd{{if eq .FirmwareVersion "unknown"}} class="warn"{{end}}>{{.FirmwareVersion}}</dd></div>
      <div><dt>commit</dt><dd>{{.GitCommit}}</dd></div>
      <div><dt>model</dt><dd>{{.RobotModel}}</dd></div>
      <div><dt>uptime</dt><dd>{{printf "%.0f" .UptimeSeconds}}s</dd></div>
      <div><dt>joint messages</dt><dd>{{.JointMessages}}</dd></div>
    </dl>
    {{if and .Reasons (not .Stale)}}
    <ul class="reasons">{{range .Reasons}}<li>{{.}}</li>{{end}}</ul>
    {{end}}
    {{if .Stale}}
    <ul class="reasons">
      <li>nothing received recently; whatever it last said is no longer evidence</li>
    </ul>
    {{end}}
  </section>
  {{end}}
</main>
<footer class="site"><p>
  Refreshes every 10s. Losing this page does not affect any robot &mdash;
  reports are one-way and a robot never waits on a reply.
</p></footer>
</body>
</html>`
