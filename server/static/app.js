// --- State ---
let ws = null;
let logPollTimer = null;
let statusPollTimer = null;
let logOffset = 0;
let currentCamView = 'operator';

// --- Init ---
document.addEventListener('DOMContentLoaded', () => {
    refreshRecordings();
    startStatusPolling();
    switchCam('operator');
    updateSidebarPanel();

    document.getElementById('sessionSelect').addEventListener('change', () => {
        updateSidebarPanel();
        pollStatus();
    });

    // Handle feed errors (show "No feed" when stream unavailable)
    document.getElementById('imgOperator').onerror = () => {
        document.getElementById('offlineOperator').style.display = 'block';
    };
    document.getElementById('imgOperator').onload = () => {
        document.getElementById('offlineOperator').style.display = 'none';
    };
    document.getElementById('imgRobot').onerror = () => {
        document.getElementById('offlineRobot').style.display = 'block';
    };
    document.getElementById('imgRobot').onload = () => {
        document.getElementById('offlineRobot').style.display = 'none';
    };
});

// --- Sidebar panel switching ---
function updateSidebarPanel() {
    const session = document.getElementById('sessionSelect').value;
    const recordPanel = document.getElementById('recordPanel');
    const pipelinePanel = document.getElementById('pipelinePanel');
    if (session) {
        recordPanel.classList.add('hidden');
        pipelinePanel.classList.remove('hidden');
    } else {
        recordPanel.classList.remove('hidden');
        pipelinePanel.classList.add('hidden');
    }
}

// --- Sidebar toggle ---
function toggleSidebar() {
    document.getElementById('sidebar').classList.toggle('collapsed');
}

// --- Camera switching ---
function switchCam(view) {
    currentCamView = view;
    const container = document.getElementById('feedContainer');
    const opFeed = document.getElementById('feedOperator');
    const robFeed = document.getElementById('feedRobot');

    // Update tabs
    document.getElementById('tabOperator').classList.toggle('active', view === 'operator');
    document.getElementById('tabRobot').classList.toggle('active', view === 'robot');
    document.getElementById('tabSplit').classList.toggle('active', view === 'split');

    if (view === 'operator') {
        container.className = 'feed-container single';
        opFeed.classList.remove('hidden');
        robFeed.classList.add('hidden');
    } else if (view === 'robot') {
        container.className = 'feed-container single';
        opFeed.classList.add('hidden');
        robFeed.classList.remove('hidden');
    } else {
        container.className = 'feed-container split';
        opFeed.classList.remove('hidden');
        robFeed.classList.remove('hidden');
    }
}

// --- Recordings ---
let recordingsData = [];

async function refreshRecordings() {
    try {
        const res = await fetch('/api/recordings');
        recordingsData = await res.json();
        const select = document.getElementById('sessionSelect');
        const prev = select.value;
        select.innerHTML = '<option value="">Select a session...</option>';

        for (const r of recordingsData) {
            if (!r.name.startsWith('session_')) continue;
            const opt = document.createElement('option');
            opt.value = r.path;
            opt.textContent = r.name;
            select.appendChild(opt);
        }
        if (prev) select.value = prev;
    } catch (e) {
        console.error('Failed to load recordings:', e);
    }
}

function getSelectedRecording() {
    const path = document.getElementById('sessionSelect').value;
    return recordingsData.find(r => r.path === path) || null;
}

// --- Pipeline actions ---
async function startRecording() {
    const duration = parseInt(document.getElementById('recordDuration').value) || 60;
    const res = await fetch('/api/pipeline/record', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ duration })
    });
    const data = await res.json();
    addLog(data.message);
    startLogPolling();
}

async function stopRecording() {
    await fetch('/api/pipeline/stop', { method: 'POST' });
    addLog('Recording stopped.');
    refreshRecordings();
}

async function buildMap() {
    const session = document.getElementById('sessionSelect').value;
    if (!session) { addLog('Select a session first.'); return; }

    const res = await fetch('/api/pipeline/build-map', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ session, speed: 1.0 })
    });
    const data = await res.json();
    addLog(data.message);
    startLogPolling();
}

async function detectObjects() {
    const session = document.getElementById('sessionSelect').value;
    if (!session) { addLog('Select a session first.'); return; }

    const confidence = parseFloat(document.getElementById('detectConfidence').value) || 0.5;
    const min_detections = parseInt(document.getElementById('detectMinDet').value) || 5;
    const res = await fetch('/api/pipeline/detect-objects', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ session, confidence, min_detections })
    });
    const data = await res.json();
    addLog(data.message);
    startLogPolling();
}

async function startExport3DGS() {
    const session = document.getElementById('sessionSelect').value;
    if (!session) { addLog('Select a session first.'); return; }

    const every = parseInt(document.getElementById('exportEvery').value) || 10;
    addLog(`Starting 3DGS export: session=${session}, every=${every}`);
    try {
        const res = await fetch('/api/pipeline/export-3dgs', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ session, every })
        });
        const data = await res.json();
        addLog(data.message);
        startLogPolling();
    } catch (e) {
        addLog(`ERROR: Export request failed — ${e.message}`);
    }
}

async function goLive() {
    const session = document.getElementById('sessionSelect').value;
    if (!session) { addLog('Select a session first.'); return; }

    const primeSkip = parseInt(document.getElementById('primeSkip').value) || 17;
    const res = await fetch('/api/pipeline/go-live', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ session, prime_skip: primeSkip })
    });
    const data = await res.json();
    addLog(data.message);
    startLogPolling();
}

async function stopLive() {
    await fetch('/api/pipeline/stop-live', { method: 'POST' });
    addLog('Live session stopped.');
}

async function launchRobot() {
    const session = document.getElementById('sessionSelect').value;
    if (!session) { addLog('Select a session first.'); return; }

    const res = await fetch('/api/robot/launch', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ session })
    });
    const data = await res.json();
    addLog(data.message);

    if (data.ok) {
        const bar = document.getElementById('objectsBar');
        bar.innerHTML = data.objects.map(o =>
            `<span class="obj-tag">${o}</span>`
        ).join('');

        document.getElementById('chatInput').disabled = false;
        document.getElementById('chatSend').disabled = false;
        connectWebSocket();

        document.getElementById('ph5Status').textContent = 'active';
        document.getElementById('ph5Status').className = 'phase-status ready';

        addChatMessage('system', `Robot launched with ${data.objects.length} objects. Start chatting!`);
    }
}

async function stopPipeline() {
    await fetch('/api/pipeline/stop', { method: 'POST' });
    addLog('Pipeline stopped.');
}

// --- Log polling ---
function startLogPolling() {
    logOffset = 0;
    if (logPollTimer) clearInterval(logPollTimer);
    logPollTimer = setInterval(pollLogs, 1000);
}

async function pollLogs() {
    try {
        const res = await fetch(`/api/pipeline/logs?since=${logOffset}`);
        const data = await res.json();
        if (data.lines.length > 0) {
            for (const line of data.lines) {
                addLog(line);
                // Refresh session data when a pipeline step finishes
                if (line.includes('finished')) {
                    refreshRecordings();
                }
            }
            logOffset += data.lines.length;
        }
    } catch (e) {}
}

function addLog(text) {
    const area = document.getElementById('logArea');
    const div = document.createElement('div');
    div.className = 'log-line';
    div.textContent = text;
    area.appendChild(div);
    area.scrollTop = area.scrollHeight;
}

// --- Status polling ---
function startStatusPolling() {
    statusPollTimer = setInterval(pollStatus, 2000);
    // Run once immediately
    pollStatus();
}

async function pollStatus() {
    try {
        const [statusRes, recRes] = await Promise.all([
            fetch('/api/pipeline/status'),
            fetch('/api/recordings')
        ]);
        const data = await statusRes.json();
        recordingsData = await recRes.json();

        const dot = document.getElementById('robotDot');
        const status = document.getElementById('robotStatus');
        if (data.robot_connected) {
            dot.className = 'status-dot connected';
            status.textContent = 'Robot: connected';
        } else {
            dot.className = 'status-dot';
            status.textContent = 'Robot: disconnected';
        }

        const state = data.state;
        const rec = getSelectedRecording();

        updatePhaseStatus('ph1Status', state === 'recording' ? 'running' : 'idle');

        const mapDone = rec && rec.has_poses && rec.has_map_points;
        updatePhaseStatus('ph2Status', state === 'building_map' ? 'running' :
            (mapDone ? 'done' : 'idle'));

        const detectDone = rec && rec.has_semantic;
        updatePhaseStatus('ph3Status', state === 'detecting' ? 'running' :
            (detectDone ? 'done' : 'idle'));

        const exportDone = rec && rec.has_3dgs;
        updatePhaseStatus('ph6Status', state === 'exporting_3dgs' ? 'running' :
            (exportDone ? 'done' : 'idle'));

        updatePhaseStatus('ph4Status', state === 'going_live' ? 'running' : 'idle');

        const robotReady = rec && rec.has_room_memory;
        updatePhaseStatus('ph5Status', state === 'robot_active' ? 'running' :
            (robotReady ? 'ready' : 'idle'));

    } catch (e) {}
}

function updatePhaseStatus(id, state) {
    const el = document.getElementById(id);
    if (!el) return;
    el.textContent = state;
    const cls = state === 'done' ? ' done' : state === 'ready' ? ' ready' : state === 'running' ? ' running' : '';
    el.className = 'phase-status' + cls;
}

// --- WebSocket chat ---
function connectWebSocket() {
    if (ws) ws.close();

    const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
    ws = new WebSocket(`${protocol}//${location.host}/ws/chat`);

    ws.onmessage = (event) => {
        const data = JSON.parse(event.data);

        if (data.type === 'robot_message') {
            removeThinker();
            addChatMessage('robot', data.speech, data.action, data.target);
        } else if (data.type === 'robot_thinking') {
            showThinker();
        } else if (data.type === 'robot_status') {
            addChatMessage('system', `Robot: ${data.status}${data.label ? ' at ' + data.label : ''}`);
        }
    };

    ws.onerror = (e) => {
        console.error('WebSocket error:', e);
    };

    ws.onclose = () => {
        ws = null;
        setTimeout(connectWebSocket, 3000);
    };
}

function sendChat() {
    const input = document.getElementById('chatInput');
    const text = input.value.trim();
    if (!text) return;

    addChatMessage('user', text);
    input.value = '';

    if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ type: 'user_message', text }));
    } else {
        fetch('/api/chat', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ message: text })
        }).then(r => r.json()).then(data => {
            if (data.speech) {
                addChatMessage('robot', data.speech, data.action, data.target);
            }
        });
    }
}

function addChatMessage(role, text, action, target) {
    const container = document.getElementById('chatMessages');
    const msg = document.createElement('div');
    msg.className = `msg ${role}`;

    let html = `<div class="msg-bubble">${escapeHtml(text)}</div>`;
    if (action) {
        const actionLabels = {
            'go_to': 'Moving to',
            'look_at': 'Looking at',
            'come_to_me': 'Coming to operator',
            'go_to_gaze_object': 'Going to gazed object',
            'go_to_gaze_point': 'Going to gaze point'
        };
        const label = actionLabels[action] || action;
        const display = target ? `${label}: ${target}` : label;
        html += `<div class="msg-action">${display}</div>`;
    }
    msg.innerHTML = html;
    container.appendChild(msg);
    container.scrollTop = container.scrollHeight;
}

function showThinker() {
    removeThinker();
    const container = document.getElementById('chatMessages');
    const div = document.createElement('div');
    div.className = 'thinking';
    div.id = 'thinker';
    div.textContent = 'Robot is thinking...';
    container.appendChild(div);
    container.scrollTop = container.scrollHeight;
}

function removeThinker() {
    const t = document.getElementById('thinker');
    if (t) t.remove();
}

function escapeHtml(text) {
    const div = document.createElement('div');
    div.textContent = text;
    return div.innerHTML;
}
