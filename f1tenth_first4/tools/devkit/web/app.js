// F1TENTH devkit 프론트엔드 (빌드 도구 없음, 순수 JS)
"use strict";

const $ = (s) => document.querySelector(s);
const esc = (v) => String(v ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
const fmt = (v, d = 2) => (v === null || v === undefined || v === "" ? "—" : typeof v === "number" ? v.toFixed(d) : esc(v));

let S = null;            // /api/state
let baseline = null;     // 페이지를 처음 열었을 때 값
const dirty = {};        // id -> 새 값
const lastResult = {};   // id -> 적용 결과
let activeTab = "status";

async function api(path, body) {
  const opt = body === undefined ? {} : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
  const r = await fetch(path, opt);
  const j = await r.json().catch(() => ({ ok: false, error: `HTTP ${r.status}` }));
  if (!r.ok && j.ok !== false) j.ok = false;
  return j;
}

function toast(msg, kind = "ok") {
  const t = $("#toast");
  t.textContent = msg;
  t.className = `toast toast-${kind}`;
  clearTimeout(toast._t);
  toast._t = setTimeout(() => (t.className = "toast hidden"), 3500);
}

// ---------------- 탭 ----------------
document.querySelectorAll(".tab").forEach((b) =>
  b.addEventListener("click", () => {
    activeTab = b.dataset.tab;
    document.querySelectorAll(".tab").forEach((x) => x.classList.toggle("active", x === b));
    document.querySelectorAll(".tabpage").forEach((p) => p.classList.toggle("hidden", p.id !== `tab-${activeTab}`));
    if (activeTab === "tune") loadState();
    if (activeTab === "runs") loadRuns();
  })
);

// ---------------- 상태 폴링 ----------------
const LIVE_ROWS = [
  ["mode", "모드", (v) => esc(v ?? "—")],
  ["active_src", "활성 계획", (v) => esc(v ?? "—")],
  ["odom_v", "실제 속도 (odom)", (v) => fmt(v) + " m/s"],
  ["cmd_speed", "최종 속도 명령 (/drive)", (v) => fmt(v) + " m/s"],
  ["raw_speed", "tracker 속도 (/drive_raw)", (v) => fmt(v) + " m/s"],
  ["cmd_steer", "조향 명령", (v) => fmt(v, 3) + " rad"],
  ["lane_conf", "차선 신뢰도 / 점 수", (v, t) => `${fmt(v)} / ${fmt(t.lane_n, 0)}`],
  ["gap_conf", "통로 신뢰도 / 점 수", (v, t) => `${fmt(v)} / ${fmt(t.gap_n, 0)}`],
  ["scan_front", "라이다 정면 ±15° 최소", (v) => fmt(v) + " m"],
  ["scan_left", "라이다 좌 / 우 최소", (v, t) => `${fmt(v)} / ${fmt(t.scan_right)} m`],
  ["target_x", "추종 목표점 (x, y)", (v, t) => `${fmt(v)}, ${fmt(t.target_y)}`],
  ["battery_v", "배터리", (v) => fmt(v) + " V"],
];

function badge(el, text, kind) {
  el.textContent = text;
  el.className = `badge ${kind ? "badge-" + kind : ""}`;
}

async function pollTelemetry() {
  let t;
  try {
    t = await api("/api/telemetry");
  } catch (e) {
    badge($("#b-conn"), "서버 연결 끊김", "danger");
    return;
  }
  badge($("#b-conn"), t.error ? "텔레메트리 오류" : "연결됨", t.error ? "warn" : "ok");
  badge($("#b-mode"), `mode ${t.mode ?? "?"}`, t.mode === "LANE" ? "lane" : t.mode === "GAP" ? "gap" : "muted");
  badge($("#b-drive"), `${fmt(t.odom_v)} m/s`, "");
  badge($("#b-safety"), `safety ${t.safety ?? "?"}`, t.safety === "OK" ? "ok" : t.safety ? "danger" : "muted");
  const rec = t.record || {};
  badge($("#b-rec"), rec.recording ? `● 기록 중 ${rec.elapsed}s` : "기록 안 함", rec.recording ? "danger" : "muted");
  $("#btn-rec-start").disabled = !!rec.recording;
  $("#btn-rec-stop").disabled = !rec.recording;
  $("#rec-status").textContent = rec.recording ? `${rec.label} · ${rec.elapsed}s${rec.bag ? " · bag 녹화 중" : " · bag 없음"}` : "";

  if (activeTab !== "status") return;

  // 점검
  const checks = t.checks || [];
  const nErr = checks.filter((c) => c.level === "error").length;
  const nWarn = checks.filter((c) => c.level === "warn").length;
  badge($("#chk-sum"), nErr ? `문제 ${nErr}` : nWarn ? `주의 ${nWarn}` : "모두 OK", nErr ? "danger" : nWarn ? "warn" : "ok");
  $("#checks").innerHTML = checks
    .map((c) => `<li class="chk chk-${c.level}"><span class="dot"></span><b>${esc(c.name)}</b><span class="muted">${esc(c.detail)}</span></li>`)
    .join("");

  // 실시간 값
  $("#live").innerHTML = LIVE_ROWS.map(([k, label, f]) => `<div class="k">${label}</div><div class="v">${f(t[k], t)}</div>`).join("") +
    `<div class="k">토픽 주기</div><div class="v small">${Object.entries(t.rates || {}).map(([k, v]) => `${esc(k)} ${v.toFixed(1)}Hz`).join(" · ") || "—"}</div>`;

  // 랩
  const L = t.laps || {};
  const lapList = (arr) => (arr && arr.length ? arr.map((x, i) => `<span class="lap">${i + 1}: ${x.toFixed(2)}s</span>`).join("") : '<span class="muted">—</span>');
  $("#laps").innerHTML =
    `<div class="kv"><div class="k">자동 랩 (LANE→GAP)</div><div class="v">${lapList(L.auto_laps)}</div>` +
    `<div class="k">수동 랩</div><div class="v">${lapList(L.manual_laps)}</div>` +
    `<div class="k">최근 모드 전환</div><div class="v small">${(L.transitions || []).slice(-5).map((x) => `${esc(x.from)}→${esc(x.to)}`).join(", ") || "—"}</div></div>`;

  // 로그
  const showInfo = $("#log-info").checked;
  const logs = (t.logs || []).filter((l) => showInfo || l.level !== "INFO" && l.level !== "DEBUG" || /param updated|mode/.test(l.msg));
  $("#logs").innerHTML = logs.slice(-20).reverse()
    .map((l) => `<div class="log log-${esc(l.level)}"><span class="muted">${esc(l.time)}</span> <b>${esc(l.node)}</b> ${esc(l.msg)}</div>`)
    .join("") || '<div class="muted">없음</div>';
}

$("#btn-lap").onclick = async () => { await api("/api/marker", { tag: "lap", text: "manual lap" }); toast("랩 기록"); };
$("#btn-lap-reset").onclick = async () => { await api("/api/laps/reset", {}); toast("랩 초기화"); };

// ---------------- 튜닝 ----------------
async function loadState() {
  const s = await api("/api/state");
  if (s.ok === false) return toast(s.error, "danger");
  S = s;
  if (!baseline) baseline = { ...s.values, ...s.pending };
  $("#title").textContent = s.site_title + (s.mode === "mock" ? " (mock)" : "");
  document.title = $("#title").textContent;
  renderFields();
  renderPresets();
  renderHistory();
}

function curValue(f) {
  if (f.id in dirty) return dirty[f.id];
  if (S.pending && f.id in S.pending) return S.pending[f.id];
  return S.values[f.id];
}

function inputFor(f, v, disabled) {
  const dis = disabled ? "disabled" : "";
  if (f.type === "bool")
    return `<label class="switch"><input type="checkbox" data-id="${f.id}" ${v ? "checked" : ""} ${dis}><span></span></label>`;
  if (f.type === "enum")
    return `<select class="input" data-id="${f.id}" ${dis}>${f.options.map((o) => `<option ${o === v ? "selected" : ""}>${esc(o)}</option>`).join("")}</select>`;
  const val = v === undefined || v === null ? "" : v;
  return `<input type="range" data-id="${f.id}" data-kind="range" min="${f.min}" max="${f.max}" step="${f.step}" value="${val}" ${dis}>` +
    `<input type="number" class="input num" data-id="${f.id}" data-kind="num" min="${f.min}" max="${f.max}" step="${f.step}" value="${val}" ${dis}>`;
}

function renderFields() {
  const q = $("#filter").value.trim().toLowerCase();
  const onlyChanged = $("#only-changed").checked;
  const groups = {};
  for (const f of S.fields) {
    const hay = `${f.label} ${f.key} ${f.node} ${f.group}`.toLowerCase();
    if (q && !hay.includes(q)) continue;
    const v = curValue(f);
    if (onlyChanged && baseline && baseline[f.id] === v && !(f.id in dirty)) continue;
    (groups[f.group] ||= []).push(f);
  }
  const missing = new Set(S.missing || []);
  const html = Object.entries(groups).map(([g, fs]) => {
    const node = fs[0].node;
    const conn = S.node_connected[node];
    const nodeBadge = conn ? "" : `<span class="badge badge-danger">${esc(node)} 연결 안 됨</span>`;
    const rows = fs.map((f) => {
      const v = curValue(f);
      const miss = missing.has(f.id) && f.live;
      const pend = S.pending && f.id in S.pending;
      const r = lastResult[f.id];
      let state = "";
      if (f.id in dirty) state = '<span class="badge badge-warn">변경됨</span>';
      else if (r) state = r.ok ? (r.applied === false ? '<span class="badge badge-warn">YAML 저장</span>' : r.confirmed ? '<span class="badge badge-ok">반영 확인</span>' : '<span class="badge badge-warn" title="노드가 param updated 로그를 남기지 않았습니다. 그 노드가 이 값을 실행 중에 쓰는지 확인하세요.">반영 로그 없음</span>') : `<span class="badge badge-danger" title="${esc(r.note)}">실패</span>`;
      else if (pend) state = '<span class="badge badge-warn">재시작 대기</span>';
      const tag = f.live ? "" : '<span class="badge badge-muted">재시작</span>';
      return `<div class="field ${miss ? "missing" : ""} ${f.id in dirty ? "dirty" : ""}">
        <div class="fl"><div><b>${esc(f.label)}</b> ${tag} ${state}</div>
          <div class="muted small"><code>${esc(f.key)}</code>${f.unit ? " · " + esc(f.unit) : ""}${f.type !== "bool" && f.type !== "enum" ? ` · ${f.min}~${f.max}` : ""}${baseline && baseline[f.id] !== undefined && baseline[f.id] !== v ? ` · 처음 ${esc(baseline[f.id])}` : ""}</div>
          ${f.hint ? `<div class="hint small">${esc(f.hint)}</div>` : ""}
          ${miss ? '<div class="small danger">이 노드 버전에는 없는 파라미터</div>' : ""}</div>
        <div class="fi">${inputFor(f, v, miss || (!conn && f.live))}</div></div>`;
    }).join("");
    return `<details class="card group" open><summary><h2>${esc(g)} ${nodeBadge}</h2></summary>${rows}</details>`;
  }).join("");
  $("#groups").innerHTML = html || '<div class="card muted">조건에 맞는 파라미터가 없습니다.</div>';
  updateDirtyUI();
}

function onInput(e) {
  const el = e.target;
  const id = el.dataset.id;
  if (!id || !S) return;
  const f = S.fields.find((x) => x.id === id);
  let v;
  if (f.type === "bool") v = el.checked;
  else if (f.type === "enum") v = el.value;
  else {
    v = Number(el.value);
    if (el.value === "" || Number.isNaN(v)) return;
    if (f.type === "int") v = Math.round(v);
    const twin = el.parentElement.querySelector(el.dataset.kind === "range" ? "input[data-kind=num]" : "input[data-kind=range]");
    if (twin) twin.value = v;
  }
  const orig = S.pending && id in S.pending ? S.pending[id] : S.values[id];
  if (v === orig) delete dirty[id];
  else dirty[id] = v;
  el.closest(".field").classList.toggle("dirty", id in dirty);
  updateDirtyUI();
}
$("#groups").addEventListener("input", onInput);
$("#groups").addEventListener("change", (e) => { if (e.target.dataset.kind !== "range") onInput(e); });

function updateDirtyUI() {
  const n = Object.keys(dirty).length;
  $("#n-dirty").textContent = n;
  $("#btn-apply").disabled = n === 0;
  $("#btn-revert").disabled = n === 0;
}

$("#filter").addEventListener("input", () => S && renderFields());
$("#only-changed").addEventListener("change", () => S && renderFields());
$("#btn-reload").onclick = loadState;
$("#btn-revert").onclick = () => { for (const k in dirty) delete dirty[k]; renderFields(); };

$("#btn-apply").onclick = async () => {
  const changes = { ...dirty };
  $("#btn-apply").disabled = true;
  $("#apply-msg").textContent = "적용 중… (노드마다 반영 로그를 최대 1초 기다립니다)";
  const r = await api("/api/apply", { changes });
  if (r.results) Object.assign(lastResult, r.results);
  if (r.ok) {
    for (const k in changes) delete dirty[k];
    const res = Object.values(r.results || {});
    const nConf = res.filter((x) => x.confirmed).length;
    const nYaml = res.filter((x) => x.applied === false).length;
    const nNo = res.length - nConf - nYaml;
    $("#apply-msg").innerHTML = `적용 ${res.length}개 · 반영 확인 ${nConf} · YAML 저장 ${nYaml}${nNo ? ` · <span class="warn">반영 로그 없음 ${nNo}</span>` : ""}`;
    toast("적용 완료");
  } else {
    // 일부 성공했을 수도 있으므로 성공 항목은 dirty 에서 뺀다
    for (const [k, x] of Object.entries(r.results || {})) if (x.ok) delete dirty[k];
    $("#apply-msg").innerHTML = `<span class="danger">${esc(r.error)}</span>`;
    toast("적용 실패 — 아래 메시지 확인", "danger");
  }
  if (r.state) { S = r.state; renderFields(); renderHistory(); } else loadState();
};

// 프리셋
function renderPresets() {
  const p = S.presets || [];
  $("#presets").innerHTML = p.length
    ? "<tr><th>이름</th><th>저장 시각</th><th>메모</th><th></th></tr>" +
      p.map((x) => `<tr><td><b>${esc(x.name)}</b></td><td class="small">${esc(x.updated_at)}</td><td class="small">${esc(x.note)}</td>
        <td><button class="btn btn-sm" data-load="${esc(x.name)}">불러오기</button> <button class="btn btn-sm btn-ghost" data-del="${esc(x.name)}">삭제</button></td></tr>`).join("")
    : '<tr><td class="muted">저장된 프리셋 없음</td></tr>';
}
$("#presets").addEventListener("click", async (e) => {
  const load = e.target.dataset.load, del = e.target.dataset.del;
  if (load) {
    if (!confirm(`프리셋 "${load}" 값을 노드에 적용할까요? (주행 중이면 즉시 바뀝니다)`)) return;
    const r = await api("/api/presets/load", { name: load });
    if (r.results) Object.assign(lastResult, r.results);
    toast(r.ok ? (r.note || "프리셋 적용") : r.error, r.ok ? "ok" : "danger");
    if (r.state) { S = r.state; renderFields(); renderHistory(); }
  }
  if (del) {
    if (!confirm(`프리셋 "${del}" 를 삭제할까요?`)) return;
    const r = await api("/api/presets/delete", { name: del });
    S.presets = r.presets || [];
    renderPresets();
  }
});
$("#btn-preset-save").onclick = async () => {
  const name = $("#preset-name").value.trim();
  if (!name) return toast("프리셋 이름을 입력하세요", "warn");
  if (Object.keys(dirty).length && !confirm("아직 적용하지 않은 변경이 있습니다. 노드에 실제로 들어간 값만 저장됩니다. 계속할까요?")) return;
  const r = await api("/api/presets/save", { name, note: $("#preset-note").value.trim() });
  if (!r.ok) return toast(r.error, "danger");
  S.presets = r.presets;
  renderPresets();
  toast("프리셋 저장");
};

// YAML
$("#btn-yaml").onclick = async () => {
  const r = await api("/api/yaml");
  $("#yaml").textContent = r.ok ? r.yaml : r.error;
};
$("#btn-yaml-copy").onclick = async () => {
  const txt = $("#yaml").textContent;
  if (!txt) return toast("먼저 YAML 생성", "warn");
  try { await navigator.clipboard.writeText(txt); toast("복사됨"); }
  catch { // http(비보안) 페이지에서는 clipboard API 가 막힐 수 있음
    const r = document.createRange(); r.selectNodeContents($("#yaml"));
    const s = getSelection(); s.removeAllRanges(); s.addRange(r);
    toast("선택해 두었습니다. Ctrl+C 로 복사하세요", "warn");
  }
};
$("#btn-pending-clear").onclick = async () => {
  if (!confirm("재시작 대기 값(카메라 노드 등)을 모두 지울까요?")) return;
  const r = await api("/api/pending/clear", {});
  if (r.state) { S = r.state; renderFields(); }
  toast("비움");
};

function renderHistory() {
  const h = (S.history || []).slice().reverse();
  $("#history").innerHTML = h.length
    ? "<tr><th>시각</th><th>파라미터</th><th>이전 → 새 값</th><th>결과</th><th>출처</th></tr>" +
      h.map((x) => `<tr><td class="small">${esc(x.time)}</td><td><code>${esc(x.id)}</code></td><td>${esc(x.old)} → <b>${esc(x.new)}</b></td>
        <td class="small ${x.ok ? "" : "danger"}">${esc(x.note)}</td><td class="small">${esc(x.source)}</td></tr>`).join("")
    : '<tr><td class="muted">아직 변경 없음</td></tr>';
}

// ---------------- 기록 ----------------
async function loadRuns() {
  const r = await api("/api/runs");
  if (!r.ok) return toast(r.error, "danger");
  const sel = $("#rec-preset");
  if (!sel.options.length) {
    sel.innerHTML = Object.entries(r.presets).map(([k, label]) => `<option value="${esc(k)}">${esc(label)}</option>`).join("") +
      '<option value="none">bag 없이 (텔레메트리·이벤트만)</option>';
  }
  $("#runs").innerHTML = r.runs.length
    ? "<tr><th></th><th>run</th><th>길이</th><th>자동 랩</th><th>크기</th><th>메모</th><th>받기</th></tr>" +
      r.runs.map((x) => {
        const dl = (n) => `<a href="/api/runs/file?id=${encodeURIComponent(x.id)}&name=${encodeURIComponent(n)}">${esc(n)}</a>`;
        return `<tr><td><input type="checkbox" class="cmp" value="${esc(x.id)}"></td><td><b>${esc(x.label)}</b><div class="small muted">${esc(x.id)}${x.has_bag ? " · bag" : ""}</div></td>
          <td>${x.duration_s != null ? x.duration_s.toFixed(0) + "s" : '<span class="warn">진행/비정상 종료</span>'}</td>
          <td class="small">${(x.laps || []).map((v) => v.toFixed(1)).join(", ") || "—"}</td>
          <td class="small">${x.size_mb} MB</td><td class="small">${esc(x.notes)}</td>
          <td class="small">${dl("telemetry.csv")} · ${dl("events.jsonl")}<br>
            ${x.reports.length ? "AI: " + dl(x.reports[x.reports.length - 1]) : ""}
            <button class="btn btn-sm" data-report="${esc(x.id)}">AI 리포트 만들기</button></td></tr>`;
      }).join("")
    : '<tr><td class="muted">기록 없음</td></tr>';
}
$("#btn-runs-reload").onclick = loadRuns;
$("#btn-compare").onclick = async () => {
  const ids = [...document.querySelectorAll(".cmp:checked")].map((x) => x.value).reverse();  // 오래된 것부터
  const r = await api("/api/runs/compare", { ids });
  const pre = $("#compare");
  pre.classList.remove("hidden");
  pre.textContent = r.ok ? r.markdown : r.error;
};
$("#btn-compare-copy").onclick = async () => {
  const txt = $("#compare").textContent;
  if (!txt) return toast("먼저 비교하세요", "warn");
  try { await navigator.clipboard.writeText(txt); toast("복사됨"); }
  catch { toast("이 페이지(http)에서는 자동 복사가 막혀 있습니다. 직접 선택해 복사하세요", "warn"); }
};
$("#runs").addEventListener("click", async (e) => {
  const id = e.target.dataset.report;
  if (!id) return;
  e.target.disabled = true;
  e.target.textContent = "만드는 중… (bag 크기에 따라 수십 초)";
  const r = await api("/api/runs/report", { id });
  toast(r.ok ? "리포트 완료 — 표에서 zip 을 받으세요" : "리포트 실패: " + r.error, r.ok ? "ok" : "danger");
  loadRuns();
});

$("#btn-rec-start").onclick = async () => {
  const label = $("#rec-label").value.trim() || "run";
  const r = await api("/api/record/start", { label, notes: $("#rec-notes").value.trim(), preset: $("#rec-preset").value || "light" });
  toast(r.ok ? "기록 시작" : r.error, r.ok ? "ok" : "danger");
  pollTelemetry();
};
$("#btn-rec-stop").onclick = async () => {
  $("#btn-rec-stop").disabled = true;
  $("#rec-status").textContent = "bag 마무리 중… (최대 20초)";
  const r = await api("/api/record/stop", {});
  toast(r.ok ? "기록 저장 완료" : r.error, r.ok ? "ok" : "danger");
  loadRuns();
};
document.querySelectorAll(".mk").forEach((b) =>
  b.addEventListener("click", async () => {
    const text = $("#mk-text").value.trim() || b.textContent.trim();
    const r = await api("/api/marker", { tag: b.dataset.tag, text });
    $("#mk-msg").textContent = r.ok ? `${new Date().toLocaleTimeString()} 마커: ${b.dataset.tag} ${text}` : r.error;
    $("#mk-text").value = "";
  })
);

// ---------------- 시작 ----------------
loadState().catch((e) => toast("상태 읽기 실패: " + e, "danger"));
pollTelemetry();
setInterval(pollTelemetry, 500);
