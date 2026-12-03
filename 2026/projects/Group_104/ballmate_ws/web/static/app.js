// Simple browser controls. No inline onclick and no duplicated timers.
const element = id => document.getElementById(id);
let busy = false;
let exploring = false;
let searching = false;
let expectedModes = null;
let exploreTimer = null;
let heartbeatPending = false;
let motionVersion = 0;
let refreshing = false;
let idlePolls = 0;
let manualTimer = null;
let manualDirection = null;
let manualPending = false;
let lastMessage = 'Ready';
let lastMessageError = false;
let hsvLoaded = false;
let hsvEdited = false;
let ballSelection = null;

function message(text, error = false) {
    lastMessage = text;
    lastMessageError = error;
    renderMessage(text, error);
}

function renderMessage(text, error = false) {
    element('message').textContent = text;
    element('message').classList.toggle('error', error);
    element('search-message').textContent = text;
    element('vision-message').textContent = text;
    element('marker-message').textContent = text;
    element('rehab-message').textContent = text;
    element('mission-feedback').textContent = text;
    element('mission-feedback').classList.toggle('error', error);
}

async function post(path) {
    const response = await fetch('/api/' + path, {method: 'POST', cache: 'no-store'});
    const data = await response.json();
    if (!response.ok) throw new Error(data.detail || `HTTP ${response.status}`);
    return data;
}

async function run(path) {
    if (busy) return null;
    busy = true;
    renderMessage('Working...');
    try {
        const result = await post(path);
        message(result.message || 'Done');
        return result;
    } catch (error) {
        message(error.message, true);
        return null;
    } finally {
        busy = false;
        refresh();
    }
}

function connectionLabel(s) {
    const h = s.ros_health;
    if (s.robot && !h?.sensor_paused) return 'Robot connected';
    if (!h) return 'Robot status unknown';
    if (h.odom_fault) return 'Robot: odometry fault';
    if (h.sensor_paused) return 'Robot paused: sensors';
    if (!h.publishers['/scan'] && !h.publishers['/odom']) return 'Robot offline';
    return 'Robot: waiting for sensors';
}

async function refresh() {
    if (refreshing) return;
    refreshing = true;
    const version = motionVersion;
    try {
        const response = await fetch('/api/status', {cache: 'no-store', signal: AbortSignal.timeout(5000)});
        if (!response.ok) throw new Error('Dashboard server unavailable');
        const s = await response.json();

        element('connection').textContent = connectionLabel(s);
        element('connection').title = s.ros_health?.sensor_warning || '';
        element('mapping').textContent = s.mapping ? (s.map_ready ? 'Building' : 'Waiting for map') : 'Off';
        element('explore').textContent = s.mode === 'explore' ? 'Running' : 'Off';
        element('map-health').textContent = s.mapping ? (s.map_ready ? 'Map data received. Check RViz.' : (s.mapping_issue || 'Waiting for Cartographer to publish /map...')) : '';
        element('map-health').classList.toggle('error', !!s.mapping_issue);
        const h = s.ros_health;
        if (h) element('ros-health').textContent = `ROS publishers: scan ${h.publishers['/scan']} · odom ${h.publishers['/odom']} · map ${h.publishers['/map']} · TF laser ${h.laser_tf ? 'OK' : 'missing'} · TF IMU ${h.imu_tf ? 'OK' : 'missing'}`;
        if (s.rviz_error) element('map-health').textContent += ' | RViz: ' + s.rviz_error;
        element('nav').textContent = s.navigation ? 'Running' : 'Off';
        const v = s.vision || {};
        if (v.hsv && (!hsvLoaded || !hsvEdited)) {
            fillHSV(v.hsv);
            if (!hsvLoaded) element('show-mask').checked = !!v.mask_preview;
            hsvLoaded = true;
        }
        if (document.activeElement !== element('auto-adjust-color')) {
            element('auto-adjust-color').checked = !!v.auto_adjust;
        }
        if (document.activeElement !== element('robot-sounds')) {
            element('robot-sounds').checked = !!s.sounds_enabled;
        }
        element('test-beep').disabled = !s.sound_available || !s.sounds_enabled;
        element('camera-state').textContent = v.connected ? `Live (${v.source} · ${v.fps} processed / ${v.received_fps || '?'} received FPS · ${v.payload_mbps ?? '?'} Mbit/s · ${v.processing_ms ?? '?'} ms/frame · ${v.dropped_frames ?? 0} skipped · ${v.stale_frames ?? 0} stale)` : `Offline (${v.transport_mode || 'camera unavailable'})`;
        element('camera-state').title = `Capture age: ${v.capture_age_s ?? '?'} s; skipped = pending replacements, stale = rejected frames`;
        element('ball-state').textContent = !v.connected ? '—' :
            (v.ball ? (v.ball.distance_cm == null ? 'Detected' : `${v.ball.distance_cm} cm`) : 'Not seen');
        element('marker-state').textContent = !v.aruco ? 'ArUco unavailable' :
            (v.marker ? `ID ${v.marker.id}` + (v.marker.distance_cm == null ? '' : ` · ${v.marker.distance_cm} cm`) : 'Not seen');
        element('calibration-state').textContent = v.calibrated ? 'Distance calibrated' : 'Calibration required';
        element('search-state').textContent = s.mode === 'search_ball' ? 'Searching' : 'Off';
        element('marker-mode').textContent = ['search_marker','align_marker'].includes(s.mode) ? s.mode : 'Off';
        element('marker-detected').textContent = v.marker ? `ID ${v.marker.id}` : 'Not seen';
        element('marker-scan').textContent = ['search_ball','search_marker'].includes(s.mode) ? `${s.scan_position} / 3` : '—';
        if (s.marker_accuracy) {
            const a = s.marker_accuracy;
            element('marker-accuracy').textContent = a.available ?
                `Estimated error — sideways: ${a.lateral_error_cm} cm; distance: ${a.standoff_error_cm} cm; orientation: ${a.angle_error_deg}° (not ground truth)` :
                `Accuracy unavailable: ${a.reason}`;
        }
        element('user-state').textContent = s.user_saved ?
            `User position remembered (odometry estimate: x=${s.user_estimate.x} m, y=${s.user_estimate.y} m); only for this robot session.` :
            'User not memorized. Place robot in front of user, pointing away, and press Remember.';
        const rehab = v.rehab || {};
        element('rehab-state').textContent = rehab.recording ? 'Recording' : 'Off';
        element('rehab-patches').textContent = `${rehab.visible_patches || 0} / 2`;
        element('rehab-movements').textContent = rehab.movement_events || 0;
        element('download-observation').hidden = !rehab.file || !!rehab.recording;
        element('accuracy-download').hidden = !s.accuracy_tests_saved;
        element('search-distance').textContent = v.ball && v.ball.distance_cm != null ? `${v.ball.distance_cm} cm` : '—';
        if (['search_ball', 'search_marker'].includes(s.mode)) {
            renderMessage(`${s.message} · ${s.elapsed}s / ${s.search_timeout_s || 110}s`);
        } else if (['align_marker', 'return_user', 'mission_place'].includes(s.mode)) {
            renderMessage(`${s.message} · ${s.elapsed}s`);
        } else if (s.mode === 'explore') {
            const min = Math.floor(s.elapsed / 60);
            const sec = String(s.elapsed % 60).padStart(2, '0');
            renderMessage(`${s.message} · ${min}:${sec} / 5:00 · ${s.distance} m from start`);
        } else if (!busy) {
            renderMessage(lastMessage, lastMessageError);
            if (s.old_processes) renderMessage('Old ROS processes found. Press STOP ALL.', true);
            else if (s.mapping_failed) renderMessage('Cartographer exited. See logs/mapping.log', true);
            else if (s.navigation_failed) renderMessage('Nav2 exited. See logs/navigation.log', true);
            else if (s.mapping_issue) renderMessage(s.mapping_issue, true);
            else if (s.rviz_error) renderMessage('RViz could not open: ' + s.rviz_error, true);
        }
        acceptMotionStatus(s, version);

        element('start-mapping').disabled = busy || s.mapping || s.navigation || !s.robot || s.old_processes;
        element('stop-mapping').disabled = busy || !s.mapping;
        element('start-explore').disabled = busy || !s.map_ready || s.mode !== 'idle' || s.navigation || s.old_processes;
        element('save-map').disabled = busy || !s.map_ready || s.mode !== 'idle';
        element('start-nav').disabled = busy || !s.map_saved || s.mapping || s.navigation || s.mode !== 'idle' || s.old_processes;
        element('stop-nav').disabled = busy || !s.navigation;
        element('clear-map').disabled = busy;
        element('start-ball-search').disabled = busy || s.navigation || s.mode !== 'idle' ||
            !s.robot || !v.connected || !v.calibrated || s.old_processes;
        element('start-marker-search').disabled = busy || s.navigation || s.mode !== 'idle' ||
            !s.robot || !v.connected || !v.calibrated || !v.aruco || s.old_processes;
        element('remember-user').disabled = busy || s.mode !== 'idle' || !s.robot;
        element('return-user').disabled = busy || s.mode !== 'idle' || !s.user_saved || s.navigation;
        element('start-observation').disabled = busy || s.mode !== 'idle' || !v.connected || !!rehab.recording;
        element('stop-observation').disabled = busy || !rehab.recording;
        element('save-hsv').disabled = busy || s.mode !== 'idle';
        element('auto-calibrate-color').disabled = busy || s.mode !== 'idle' || !v.connected;
        element('hsv-normal').disabled = busy || s.mode !== 'idle';
        element('hsv-dim').disabled = busy || s.mode !== 'idle';
        element('calibrate-ball').disabled = busy || !v.connected || !v.ball || s.mode !== 'idle';
        element('calibrate-marker').disabled = busy || !v.connected || !v.marker || s.mode !== 'idle';
        updateMission(s, rehab);
        // Stop buttons are intentionally never disabled by the web UI.
    } catch (error) {
        element('connection').textContent = 'Server offline';
        renderMessage(error.message, true);
    } finally {
        refreshing = false;
    }
}

// Status requests that started before a new motion must not cancel its watchdog.
function acceptMotionStatus(s, version) {
    if (version !== motionVersion || busy || !expectedModes) return;
    if (expectedModes.includes(s.mode)) {
        idlePolls = 0;
    } else if (++idlePolls >= 2) {
        stopExploreTimer();
        message(s.message, /stopped|error/i.test(s.message));
    }
}

function stopExploreTimer() {
    clearInterval(exploreTimer);
    exploreTimer = null;
    exploring = false;
    searching = false;
    expectedModes = null;
    idlePolls = 0;
    motionVersion++;
}

async function heartbeatPulse() {
    if (!expectedModes || heartbeatPending) return;
    heartbeatPending = true;
    try {
        // Independent of status polling, map previews and video.
        const response = await fetch('/api/heartbeat', {
            method: 'POST', cache: 'no-store', signal: AbortSignal.timeout(1800)
        });
        if (!response.ok) throw new Error('Heartbeat request failed');
    } catch (_) {
        // A single failed request does not stop a valid run. Server watchdog
        // stops after 5 s without any successful heartbeat. Never auto-resume.
    } finally {
        heartbeatPending = false;
    }
}

async function startAutonomy(path, modes) {
    if (busy) return;
    stopExploreTimer();
    const version = motionVersion;
    expectedModes = modes;
    exploring = modes.includes('explore');
    searching = !exploring;
    exploreTimer = setInterval(heartbeatPulse, 400);
    heartbeatPulse();
    const result = await run(path);
    if (version !== motionVersion) return; // STOP pressed during request
    motionVersion++; // invalidate status snapshots from before acknowledgement
    idlePolls = 0;
    if (!result) stopExploreTimer();
}

function startExplore() {
    return startAutonomy('start-explore', ['explore']);
}

function startBallSearch() {
    return startAutonomy('start-ball-search', ['search_ball']);
}

async function startMarkerSearch() {
    const id = Number(element('marker-id').value);
    if (!Number.isInteger(id) || id < 0 || id > 49) {
        message('Marker ID must be 0–49', true);
        return;
    }
    const orientation = element('marker-orientation').value;
    await startAutonomy(`start-marker-search/${id}/${orientation}`, ['search_marker','align_marker']);
}

async function stopRobot() {
    stopExploreTimer();
    stopManual();
    try {
        const result = await post('stop-robot');
        message(result.message);
    } catch (error) {
        message(error.message, true);
    }
    refresh();
}

async function stopAll() {
    stopExploreTimer();
    stopManual();
    // Bypass the ordinary busy-button check: emergency action stays available.
    try {
        const result = await post('stop-all');
        message(result.message);
    } catch (error) {
        message('STOP ALL failed: ' + error.message, true);
    }
    refresh();
}

async function clearMap() {
    if (!confirm('Stop Mapping/Nav2, delete the saved BallMate map, and stay stopped?')) return;
    stopExploreTimer();
    stopManual();
    await run('clear-map');
}

// Manual movement: repeat only while held. Server stops if commands go missing.
async function manualPulse() {
    if (!manualDirection || manualPending) return;
    manualPending = true;
    try {
        await post('manual/' + manualDirection);
    } catch (error) {
        message(error.message, true);
        stopManual();
    } finally {
        manualPending = false;
    }
}

function startManual(direction) {
    if (manualDirection === direction) return;
    // Changing direction must not send a delayed STOP for the new movement.
    clearInterval(manualTimer);
    manualDirection = direction;
    manualPulse();
    manualTimer = setInterval(manualPulse, 150);
}

function stopManual() {
    if (!manualDirection) return;
    manualDirection = null;
    clearInterval(manualTimer);
    manualTimer = null;
    post('stop-robot').catch(() => {});
}

// Tabs
for (const button of document.querySelectorAll('[data-page]')) {
    button.addEventListener('click', () => {
        stopManual();
        const page = button.dataset.page;
        for (const section of document.querySelectorAll('.page')) {
            section.hidden = section.id !== page;
        }
        for (const tab of document.querySelectorAll('.tab')) {
            tab.classList.toggle('active', tab.dataset.page === page);
        }
        const titles = {navigation: 'Navigation', manual: 'Robot Control',
                        vision: 'Camera & Vision', 'find-ball': 'Find Ball',
                        'find-marker': 'Find ArUco', rehab: 'User & Exercises', mission: 'Autonomous Mission'};
        element('heading').textContent = titles[page];
        for (const [id, image] of [['vision', 'vision-video'], ['find-ball', 'search-video'],
                                   ['find-marker', 'marker-video'], ['rehab', 'rehab-video']]) {
            const img = element(image);
            if (page === id) img.src = '/api/video?t=' + Date.now();
            else img.removeAttribute('src');
        }
    });
}

// HSV color controls: only four values, saved on the laptop.
function fillHSV(values) {
    for (const key of ['h_min', 'h_max', 's_min', 'v_min']) {
        const id = key.replace('_', '-');
        element(id).value = values[key];
        element(id + '-value').textContent = values[key];
    }
}

for (const key of ['h-min', 'h-max', 's-min', 'v-min']) {
    element(key).addEventListener('input', () => {
        element(key + '-value').textContent = element(key).value;
        hsvEdited = true;
    });
}

async function saveHSV() {
    if (busy) return;
    const values = {};
    for (const key of ['h_min', 'h_max', 's_min', 'v_min']) {
        values[key] = Number(element(key.replace('_', '-')).value);
    }
    busy = true;
    try {
        const response = await fetch('/api/vision-settings', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify(values)
        });
        const data = await response.json();
        if (!response.ok) throw new Error(typeof data.detail === 'string' ? data.detail : 'Invalid HSV range');
        message(data.message);
        hsvEdited = false;
    } catch (error) {
        message(error.message, true);
    } finally {
        busy = false;
        refresh();
    }
}

element('save-hsv').addEventListener('click', saveHSV);
element('hsv-normal').addEventListener('click', () => {
    fillHSV({h_min: 5, h_max: 25, s_min: 100, v_min: 100});
    saveHSV();
});
element('hsv-dim').addEventListener('click', () => {
    fillHSV({h_min: 3, h_max: 30, s_min: 55, v_min: 45});
    saveHSV();
});
element('show-mask').addEventListener('change', async () => {
    try {
        await post('vision-mask/' + element('show-mask').checked);
    } catch (error) {
        message(error.message, true);
    }
});

// A click is optional; it helps when the detector cannot see a shadowed ball.
element('vision-video').addEventListener('click', event => {
    const img = event.currentTarget;
    if (!img.naturalWidth || !img.naturalHeight) return;
    const rect = img.getBoundingClientRect();
    const scale = Math.min(rect.width / img.naturalWidth, rect.height / img.naturalHeight);
    const w = img.naturalWidth * scale;
    const h = img.naturalHeight * scale;
    const x = (event.clientX - rect.left - (rect.width - w) / 2) / scale;
    const y = (event.clientY - rect.top - (rect.height - h) / 2) / scale;
    if (x < 0 || x >= img.naturalWidth || y < 0 || y >= img.naturalHeight) return;
    ballSelection = {x: Math.round(x), y: Math.round(y)};
    element('ball-selection').textContent = `Selected ball center: ${ballSelection.x}, ${ballSelection.y}`;
});

element('auto-calibrate-color').addEventListener('click', async () => {
    if (busy) return;
    busy = true;
    try {
        const response = await fetch('/api/auto-calibrate-color', {
            method: 'POST', headers: {'Content-Type': 'application/json'},
            body: JSON.stringify(ballSelection || {})
        });
        const data = await response.json();
        if (!response.ok) throw new Error(data.detail || 'Color calibration failed');
        message(data.message);
        ballSelection = null;
        hsvEdited = false;
        element('ball-selection').textContent = 'No point selected (the current detected ball will be used).';
    } catch (error) {
        message(error.message, true);
    } finally {
        busy = false;
        refresh();
    }
});

element('auto-adjust-color').addEventListener('change', async () => {
    try {
        const result = await post('auto-color/' + element('auto-adjust-color').checked);
        message(result.message);
    } catch (error) { message(error.message, true); refresh(); }
});

element('robot-sounds').addEventListener('change', async () => {
    try {
        const result = await post('robot-sounds/' + element('robot-sounds').checked);
        message(result.message);
    } catch (error) { message(error.message, true); refresh(); }
});
element('test-beep').addEventListener('click', () => run('test-beep'));

// One clear action per button.
element('start-mapping').addEventListener('click', () => run('start-mapping'));
element('stop-mapping').addEventListener('click', () => {stopExploreTimer(); run('stop-mapping');});
element('start-explore').addEventListener('click', startExplore);
element('stop-robot').addEventListener('click', stopRobot);
element('save-map').addEventListener('click', () => run('save-map'));
element('clear-map').addEventListener('click', clearMap);
element('start-nav').addEventListener('click', () => run('start-navigation'));
element('stop-nav').addEventListener('click', () => run('stop-navigation'));
element('stop-all').addEventListener('click', stopAll);
element('manual-stop').addEventListener('click', stopRobot);
element('calibrate-ball').addEventListener('click', () => run('calibrate/ball'));
element('calibrate-marker').addEventListener('click', () => run('calibrate/marker'));
element('start-ball-search').addEventListener('click', startBallSearch);
element('stop-ball-search').addEventListener('click', stopRobot);
element('start-marker-search').addEventListener('click', startMarkerSearch);
element('save-accuracy').addEventListener('click', async () => {
    for (const id of ['actual-left', 'actual-front', 'actual-angle']) {
        if (element(id).value.trim() === '') {
            message('Measure all three values before saving the accuracy test', true);
            return;
        }
    }
    const values = {left_cm: Number(element('actual-left').value),
                    front_cm: Number(element('actual-front').value),
                    angle_deg: Number(element('actual-angle').value)};
    try {
        const response = await fetch('/api/accuracy-test', {
            method: 'POST', headers: {'Content-Type':'application/json'},
            body: JSON.stringify(values)
        });
        const data = await response.json();
        if (!response.ok) throw new Error(JSON.stringify(data.detail));
        message(data.message);
    } catch (error) { message(error.message, true); }
});
element('stop-marker-search').addEventListener('click', stopRobot);
element('remember-user').addEventListener('click', () => run('remember-user'));
element('return-user').addEventListener('click', () => startAutonomy('return-user', ['return_user']));
element('stop-user-robot').addEventListener('click', stopRobot);
element('start-observation').addEventListener('click', () => run('start-observation'));
element('stop-observation').addEventListener('click', () => run('stop-observation'));

// Mouse/touch
for (const button of document.querySelectorAll('[data-direction]')) {
    button.addEventListener('pointerdown', event => {
        event.preventDefault();
        button.setPointerCapture(event.pointerId);
        startManual(button.dataset.direction);
    });
    button.addEventListener('pointerup', stopManual);
    button.addEventListener('pointercancel', stopManual);
    button.addEventListener('lostpointercapture', stopManual);
}

// WASD
const keys = {w: 'forward', a: 'left', s: 'backward', d: 'right'};
document.addEventListener('keydown', event => {
    if (element('manual').hidden || event.repeat) return;
    const direction = keys[event.key.toLowerCase()];
    if (direction) {
        event.preventDefault();
        startManual(direction);
    }
});
document.addEventListener('keyup', event => {
    if (keys[event.key.toLowerCase()]) stopManual();
});
window.addEventListener('blur', stopManual);
document.addEventListener('pagehide', () => {
    stopManual();
    if (exploring || searching) navigator.sendBeacon('/api/stop-robot');
});
// Switching to RViz must not stop Auto Explore.
// The server still stops movement if heartbeats disappear.
document.addEventListener('visibilitychange', () => {
    if (document.hidden) stopManual();
});

// Mission controls reuse the same heartbeat and stop functions.
function updateMission(s, rehab) {
    const m = s.mission;
    const idle = !busy && s.mode === 'idle' && s.robot && !s.navigation && !s.old_processes && !rehab.recording;
    const ready = idle && s.map_ready && m.active_session;
    element('mission-start').disabled = !idle;
    element('mission-start').textContent = s.mapping ? 'Restart Mission & Mapping' : 'Start Mission & Mapping';
    element('mission-start').title = s.mapping ? 'Start a fresh SLAM session at the current user position' : 'Remember user and start SLAM';
    element('mission-explore').disabled = !ready || m.deployed;
    element('mission-plan').disabled = !ready || !m.user || m.deployed;
    element('mission-drive').disabled = !ready || m.state !== 'planned';
    element('mission-save').disabled = !ready;
    element('mission-deploy').disabled = !ready || !((m.state==='placed' && !m.deployed) || (m.state==='stopped' && m.deployed && !m.retreat_complete));
    element('mission-observe').disabled = !ready || !m.deployed || !m.retreat_complete;
    element('mission-return-goal').disabled = !ready || !m.deployed || !m.retreat_complete;
    element('mission-return-user').disabled = !ready || !m.start_pose;
    const v=s.vision || {};
    const cameraReady=v.connected && v.calibrated;
    const canFind=!busy && s.mode==='idle' && s.robot && s.map_ready && m.active_session && !s.navigation && !s.old_processes && !m.localization_fault && m.deployed && m.retreat_complete && cameraReady;
    element('mission-record').disabled = !ready || m.state!=='observing' || !v.connected;
    element('mission-find-ball').disabled = !canFind;
    element('mission-auto-retrieve').disabled = !canFind;
    element('mission-collect').disabled = !ready || m.deployed || !m.ball_position || m.virtual_ball || !cameraReady;
    element('mission-auto-setup').disabled = !ready || !m.user || m.deployed;
    if (m.localization_fault) {
        for (const id of ['explore','plan','drive','deploy','observe','return-goal','return-user','collect','auto-setup','record']) element('mission-'+id).disabled=true;
    }
    element('mission-map-state').textContent = s.mapping ? (s.map_ready ? 'Live SLAM map ready — keep Mapping running.' : (s.mapping_issue || 'Waiting for SLAM map...')) : 'Mapping is off.';
    element('mission-state').textContent = `${m.state}: ${m.message}` + (m.session && !m.active_session ? ' (SLAM session ended; start a new mission.)' : '');
    const formatPose = p => p ? `x=${p[0].toFixed(3)} m, y=${p[1].toFixed(3)} m` + (p.length === 3 ? `, yaw=${(p[2]*180/Math.PI).toFixed(1)}°` : '') : '—';
    element('mission-poses').textContent = `User (map): ${formatPose(m.user)}\nUser at start (odom): ${formatPose(m.user_odom)}\nTarget: ${formatPose(m.target)}\nReached pose: ${formatPose(m.dock_pose)}` + (m.area != null ? `\nLocal free area: ${(m.area*100).toFixed(0)}% · map clearance: ${m.clearance.toFixed(2)} m` : '');
    element('mission-poses').textContent += `\nInitial robot: ${formatPose(m.start_pose)}\nGate pose: ${formatPose(m.dock_pose)}\nDock entry: ${formatPose(m.entry_pose)}\nObservation pose: ${formatPose(m.observation_pose)}\nLast reached: ${formatPose(m.reached)}\nRecorded departure points: ${m.exit_path.length}` + (m.error ? `\nEstimated error: ${(m.error[0]*100).toFixed(1)} cm / ${(m.error[1]*180/Math.PI).toFixed(1)}°` : '');
    element('mission-poses').textContent += `\nBall estimate: ${formatPose(m.ball_position)}\nVirtual gates: ${m.gate_attached ? 'attached' : 'detached'} / ${m.gate_closed ? 'closed' : 'open'}\nVirtual ball: ${m.virtual_ball ? 'collected' : 'not collected'}\nAuto queue: ${m.auto_steps.join(' → ') || '—'}\n${m.events.join('\n')}`;
    if (s.ros_health) {
        const h=s.ros_health;
        const fmt = v => v == null ? '—' : v.toFixed(3);
        element('mission-poses').textContent += `\nSensor time age: scan ${fmt(h.scan_stamp_age_s)} s / odom ${fmt(h.odom_stamp_age_s)} s\nMap age: ${fmt(h.map_age_s)} s · received ${h.map_received ?? '—'} · rejected ${h.map_rejected ?? '—'}` + (h.sensor_warning ? `\n${h.sensor_warning}` : '') + (h.last_sensor_issue ? `\nLast sensor issue: ${h.last_sensor_issue.reason}` : '');
    }
    const image = element('mission-map');
    if (m.image && image.getAttribute('src') !== m.image) image.src = m.image;
    image.hidden = !m.image;
    element('mission-legend').hidden = !m.image;
}
element('mission-start').addEventListener('click', () => run('mission/start'));
element('mission-explore').addEventListener('click', startExplore);
element('mission-plan').addEventListener('click', () => run('mission/plan'));
element('mission-drive').addEventListener('click', () => startAutonomy('mission/drive', ['mission_place']));
for (const step of ['deploy', 'observe', 'return-goal', 'return-user', 'find-ball', 'collect', 'auto-setup', 'auto-retrieve']) {
    element('mission-' + step).addEventListener('click', () => startAutonomy('mission/' + step, ['mission_place']));
}
element('mission-record').addEventListener('click', () => run('mission/record'));
element('mission-save').addEventListener('click', () => run('save-map'));
element('mission-stop').addEventListener('click', stopRobot);
element('mission-stop-all').addEventListener('click', stopAll);

setInterval(refresh, 1500);
refresh();
