(() => {
    const points = [];
    const checkpoints = [];
    const origin = { lat: 47.480718234114995, lon: -0.6024181548374733 };
    let position = { ...origin };
    let heading = 0;
    let altitude = null;
    let manual = false;
    let progMode = false;
    let gnssSocket = null;
    let validPositionCount = 0;
    let lastGnssPointKey = "";







    //3d test
    const csvRows = document.getElementById('csvRows');
    const emptyRows = document.getElementById('emptyRows');
    const downloadCsv = document.getElementById('downloadCsv');
    const cpRows = document.getElementById('cpRows');
    const emptyCpRows = document.getElementById('emptyCpRows');
    const mapCanvas = document.getElementById('mapCanvas');





const track3d = { x: [], y: [], z: [], t: [], latitude: [], longitude: [], altitude: [] };
let ref3d = null;               // premier point = origine locale
let lastPlotTime = 0;

function pushPoint3d(lat, lon, alt) {
    if (!Number.isFinite(alt)) return;
    if (!ref3d) {
        ref3d = { lat, lon, alt };
        document.getElementById('plot3dOrigin').textContent =
            `Origine GNSS : ${lat.toFixed(7)}°, ${lon.toFixed(7)}° · ${alt.toFixed(2)} m`;
    }
    const R = 111320; // mètres par degré de latitude
    track3d.x.push((lon - ref3d.lon) * R * Math.cos(ref3d.lat * Math.PI / 180)); // Est (m)
    track3d.y.push((lat - ref3d.lat) * R);                                       // Nord (m)
    track3d.z.push(alt - ref3d.alt);                                             // Altitude relative (m)
    track3d.t.push(track3d.t.length);
    track3d.latitude.push(lat);
    track3d.longitude.push(lon);
    track3d.altitude.push(alt);
}

function getTrackSplinePoints(track, samplesPerSegment = 12) {
    const count = track.x.length;
    if (count < 3) {
        return { x: [...track.x], y: [...track.y], z: [...track.z], t: [...track.t] };
    }

    const curve = { x: [], y: [], z: [], t: [] };
    const interpolate = (p0, p1, p2, p3, amount) => 0.5 * (
        2 * p1 +
        (-p0 + p2) * amount +
        (2 * p0 - 5 * p1 + 4 * p2 - p3) * amount ** 2 +
        (-p0 + 3 * p1 - 3 * p2 + p3) * amount ** 3
    );

    for (let i = 0; i < count - 1; i++) {
        const p0 = Math.max(0, i - 1);
        const p1 = i;
        const p2 = i + 1;
        const p3 = Math.min(count - 1, i + 2);

        for (let step = i === 0 ? 0 : 1; step <= samplesPerSegment; step++) {
            const amount = step / samplesPerSegment;
            curve.x.push(interpolate(track.x[p0], track.x[p1], track.x[p2], track.x[p3], amount));
            curve.y.push(interpolate(track.y[p0], track.y[p1], track.y[p2], track.y[p3], amount));
            curve.z.push(interpolate(track.z[p0], track.z[p1], track.z[p2], track.z[p3], amount));
            curve.t.push(track.t[p1] + (track.t[p2] - track.t[p1]) * amount);
        }
    }

    return curve;
}

function renderPlot3d(force = false) {
    const now = Date.now();
    if (!force && now - lastPlotTime < 1000) return;   // 1 rafraîchissement par seconde max
    lastPlotTime = now;
    const spline = getTrackSplinePoints(track3d);
    const maxDistanceFromOrigin = values => values.reduce((max, value) => Math.max(max, Math.abs(value)), 0);
    const axisLength = Math.max(
        maxDistanceFromOrigin(spline.x),
        maxDistanceFromOrigin(spline.y),
        maxDistanceFromOrigin(spline.z),
        1
    ) * 0.15;
    const axisRange = values => {
        const [minimum, maximum] = values.reduce(
            ([min, max], value) => [Math.min(min, value), Math.max(max, value)],
            [0, 0]
        );
        return [Math.min(minimum, -axisLength * 0.1), Math.max(maximum, axisLength) * 1.1];
    };
    const traces = [{
        type: 'scatter3d',
        mode: 'lines',
        name: 'Trajectoire',
        x: spline.x, y: spline.y, z: spline.z,
        line: { width: 8, color: spline.t, colorscale: 'Viridis' },
        hoverinfo: 'skip'
    }, {
        type: 'scatter3d',
        mode: 'markers',
        name: 'Points du robot',
        x: track3d.x, y: track3d.y, z: track3d.z,
        customdata: track3d.latitude.map((lat, index) => [lat, track3d.longitude[index], track3d.altitude[index]]),
        marker: { size: 6, color: '#111111', line: { color: '#ffffff', width: 1 } },
        hovertemplate: 'Point %{pointNumber}<br>Est %{x:.2f} m<br>Nord %{y:.2f} m<br>Alt. relative %{z:.2f} m<br>Latitude %{customdata[0]:.7f}°<br>Longitude %{customdata[1]:.7f}°<br>Altitude %{customdata[2]:.2f} m<extra></extra>'
    }];

    [
        { name: 'Est (X)', color: '#e05252', u: axisLength, v: 0, w: 0 },
        { name: 'Nord (Y)', color: '#398c57', u: 0, v: axisLength, w: 0 },
        { name: 'Altitude (Z)', color: '#477fce', u: 0, v: 0, w: axisLength }
    ].forEach(axis => traces.push({
        type: 'cone',
        name: axis.name,
        x: [0],
        y: [0],
        z: [0],
        u: [axis.u],
        v: [axis.v],
        w: [axis.w],
        anchor: 'tail',
        sizemode: 'absolute',
        sizeref: axisLength * 0.25,
        colorscale: [[0, axis.color], [1, axis.color]],
        showscale: false,
        hovertemplate: `${axis.name}<extra></extra>`
    }));

    if (track3d.x.length) {
        const lastIndex = track3d.x.length - 1;
        traces.push({
            type: 'scatter3d',
            mode: 'markers',
            name: 'Position actuelle',
            x: [track3d.x[lastIndex]],
            y: [track3d.y[lastIndex]],
            z: [track3d.z[lastIndex]],
            customdata: [[track3d.latitude[lastIndex], track3d.longitude[lastIndex], track3d.altitude[lastIndex]]],
            marker: {
                size: 7,
                color: '#e05252',
                symbol: 'diamond',
                line: { color: '#ffffff', width: 1.5 }
            },
            hovertemplate: 'Position actuelle du robot<br>Latitude %{customdata[0]:.7f}°<br>Longitude %{customdata[1]:.7f}°<br>Altitude %{customdata[2]:.2f} m<extra></extra>'
        });
    }

    if (typeof Plotly === 'undefined') {
        console.error('Plotly est indisponible : impossible d’afficher le graphique 3D.');
        return;
    }

    Plotly.react('plot3d', traces, {
        margin: { l: 0, r: 0, t: 0, b: 0 },
        showlegend: false,
        scene: {
            uirevision: 'robot-track',
            aspectmode: 'data',                       // échelles réelles en mètres
            xaxis: { title: 'Est (m)', range: axisRange(spline.x) },
            yaxis: { title: 'Nord (m)', range: axisRange(spline.y) },
            zaxis: { title: 'Alt. (m)', range: axisRange(spline.z) }
        }
    }, { responsive: true, displaylogo: false })
        .catch(error => console.error('Erreur lors du rendu du graphique 3D :', error));
}



//3d test!











    const leafletMap = L.map(mapCanvas, { zoomControl: false }).setView([position.lat, position.lon], 17);
    L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 19 }).addTo(leafletMap);
    L.control.zoom({ position: 'topright' }).addTo(leafletMap);

    const routeCoordinates = [[position.lat, position.lon]];
    const routeLine = L.polyline(routeCoordinates, { color: '#39845a', weight: 3, opacity: .9 }).addTo(leafletMap);
    const cpLayer = L.layerGroup().addTo(leafletMap);

    const sensorIcon = L.divIcon({
        className: 'sensor-marker-wrapper',
        html: '<div class="sensor-marker"><svg viewBox="0 0 32 32" fill="none"><circle cx="16" cy="16" r="14" fill="#ffffff" fill-opacity=".92"/><path d="M16 5 23 23l-7-4-7 4L16 5Z" fill="#267349" stroke="#ffffff" stroke-width="1.2" stroke-linejoin="round"/></svg></div>',
        iconSize: [32, 32], iconAnchor: [16, 16]
    });
    const sensorMarker = L.marker([position.lat, position.lon], { icon: sensorIcon, interactive: false }).addTo(leafletMap);

    function updateMap() {
        sensorMarker.setLatLng([position.lat, position.lon]);
        routeLine.setLatLngs(routeCoordinates);
    }

    // Interpolation par spline de Catmull-Rom pour la trajectoire optimale en courbe
    function getCatmullRomSplinePoints(pts, numPoints = 20) {
        if (pts.length < 2) return pts.map(p => [p.lat, p.lon]);
        
        const extended = [pts[0], ...pts, pts[pts.length - 1]];
        const curve = [];

        for (let i = 0; i < extended.length - 3; i++) {
            const p0 = extended[i];
            const p1 = extended[i + 1];
            const p2 = extended[i + 2];
            const p3 = extended[i + 3];

            for (let j = 0; j <= numPoints; j++) {
                if (i < extended.length - 4 && j === numPoints) continue;
                const t = j / numPoints;
                const tt = t * t;
                const ttt = tt * t;

                const qx = 0.5 * ((2 * p1.lat) + (-p0.lat + p2.lat) * t + (2 * p0.lat - 5 * p1.lat + 4 * p2.lat - p3.lat) * tt + (-p0.lat + 3 * p1.lat - 3 * p2.lat + p3.lat) * ttt);
                const qy = 0.5 * ((2 * p1.lon) + (-p0.lon + p2.lon) * t + (2 * p0.lon - 5 * p1.lon + 4 * p2.lon - p3.lon) * tt + (-p0.lon + 3 * p1.lon - 3 * p2.lon + p3.lon) * ttt);

                curve.push([qx, qy]);
            }
        }
        return curve;
    }

    let cpSplineLine = null;

    function parseCsvRow(line, delimiter) {
        const fields = [];
        let field = '';
        let quoted = false;

        for (let i = 0; i < line.length; i++) {
            const character = line[i];
            if (character === '"') {
                if (quoted && line[i + 1] === '"') {
                    field += '"';
                    i++;
                } else {
                    quoted = !quoted;
                }
            } else if (character === delimiter && !quoted) {
                fields.push(field.trim());
                field = '';
            } else {
                field += character;
            }
        }

        if (quoted) throw new Error('guillemet non fermé');
        fields.push(field.trim());
        return fields;
    }

    function parseCheckpointCsv(csvText) {
        const rows = csvText.replace(/^\uFEFF/, '').split(/\r\n?|\n/);
        const firstRow = rows.find(row => row.trim());
        if (!firstRow) throw new Error('le fichier est vide');

        const delimiter = (firstRow.match(/;/g) || []).length > (firstRow.match(/,/g) || []).length ? ';' : ',';
        const firstFields = parseCsvRow(firstRow, delimiter);
        const normalizeHeader = value => value.toLowerCase().replace(/[\s_-]/g, '');
        const latitudeHeaders = ['lat', 'latitude'];
        const longitudeHeaders = ['lon', 'lng', 'long', 'longitude'];
        let latitudeIndex = firstFields.findIndex(value => latitudeHeaders.includes(normalizeHeader(value)));
        let longitudeIndex = firstFields.findIndex(value => longitudeHeaders.includes(normalizeHeader(value)));
        let firstDataRow = 0;

        if (latitudeIndex !== -1 && longitudeIndex !== -1) {
            firstDataRow = rows.indexOf(firstRow) + 1;
        } else {
            latitudeIndex = 0;
            longitudeIndex = 1;
        }

        const imported = [];
        const invalidLines = [];
        rows.forEach((row, index) => {
            if (index < firstDataRow || !row.trim()) return;

            const fields = parseCsvRow(row, delimiter);
            const parseCoordinate = value => {
                const normalized = delimiter === ';' ? value.replace(',', '.') : value;
                return normalized.trim() === '' ? NaN : Number(normalized);
            };
            const lat = parseCoordinate(fields[latitudeIndex] || '');
            const lon = parseCoordinate(fields[longitudeIndex] || '');
            if (!Number.isFinite(lat) || lat < -90 || lat > 90 || !Number.isFinite(lon) || lon < -180 || lon > 180) {
                invalidLines.push(index + 1);
                return;
            }
            imported.push({ id: imported.length + 1, lat, lon, reached: false });
        });

        if (invalidLines.length) {
            throw new Error(`coordonnées invalides aux lignes ${invalidLines.join(', ')}`);
        }
        if (!imported.length) throw new Error('aucun checkpoint trouvé');
        return imported;
    }

    function syncCheckpointsToRobot() {
        if (!gnssSocket || gnssSocket.readyState !== WebSocket.OPEN) return false;
        gnssSocket.send(JSON.stringify({ action: 'clear_route' }));
        checkpoints.forEach(cp => {
            gnssSocket.send(JSON.stringify({ action: 'add_checkpoint', lat: cp.lat, lng: cp.lon }));
        });
        return true;
    }

    function renderCheckpoints() {
        console.log("[PROG] Rendu des checkpoints, total :", checkpoints.length);
        cpRows.innerHTML = '';
        cpLayer.clearLayers();
        
        if (emptyCpRows) {
            emptyCpRows.style.display = checkpoints.length > 0 ? 'none' : 'block';
        }

        checkpoints.forEach((cp) => {
            // Ajout dans le tableau HTML
            const row = document.createElement('tr');
            const badgeClass = cp.reached ? 'badge-reached' : 'badge-pending';
            const badgeText = cp.reached ? 'Atteint' : 'En attente';
            row.innerHTML = `<td>#${cp.id}</td><td>${cp.lat.toFixed(6)}</td><td>${cp.lon.toFixed(6)}</td><td><span class="badge-status ${badgeClass}">${badgeText}</span></td>`;
            cpRows.appendChild(row);

            // Ajout du marqueur sur la carte Leaflet
            const markerColor = cp.reached ? '#888888' : '#27734b';
            L.circleMarker([cp.lat, cp.lon], { 
                radius: 7, 
                color: '#ffffff', 
                weight: 2, 
                fillColor: markerColor, 
                fillOpacity: 1 
            }).bindPopup(`Checkpoint #${cp.id}<br>Statut: ${badgeText}`).addTo(cpLayer);
        });

        // Tracé de la spline si on a au moins 2 points
        if (checkpoints.length >= 2) {
            const smoothCoords = getCatmullRomSplinePoints(checkpoints, 25);
            cpSplineLine = L.polyline(smoothCoords, {
                color: '#d2913b',
                weight: 3.5,
                opacity: 0.85,
                dashArray: '4, 4'
            }).addTo(cpLayer); // On l'ajoute directement au cpLayer pour un nettoyage facile
        }
    }

    // Gestion du mode PROG
    const progButton = document.getElementById('progButton');
    progButton.addEventListener('click', () => {
        progMode = !progMode;
        progButton.classList.toggle('active', progMode);
        if (progMode) {
            if (gnssSocket && gnssSocket.readyState === WebSocket.OPEN) {
                gnssSocket.send(JSON.stringify({ action: "manual_move", direction: "STOP" }));
                gnssSocket.send(JSON.stringify({ action: "clear_route" }));
            }
            progButton.style.background = '#d8f2dc';
            document.getElementById('controlCaption').textContent = "Mode PROG actif · Cliquez sur la carte pour ajouter des checkpoints";
        } else {
            progButton.style.background = '';
            document.getElementById('controlCaption').textContent = "Mode automatique";
        }
    });

    leafletMap.on('click', (e) => {
        console.log("[MAP] Clic détecté sur la carte, progMode =", progMode);
        if (!progMode) return;
        
        const newCp = { 
            id: checkpoints.length + 1, 
            lat: e.latlng.lat, 
            lon: e.latlng.lng, 
            reached: false 
        };
        checkpoints.push(newCp);
        renderCheckpoints();

        if (gnssSocket && gnssSocket.readyState === WebSocket.OPEN) {
            gnssSocket.send(JSON.stringify({ action: "add_checkpoint", lat: newCp.lat, lng: newCp.lon }));
        }
    });

    const checkpointCsvInput = document.getElementById('checkpointCsvInput');                                               //mise en place du bouton et création des fichiers
    document.getElementById('uploadCheckpointCsv').addEventListener('click', () => checkpointCsvInput.click());             //mise en place du bouton et création des fichiers
    checkpointCsvInput.addEventListener('change', async () => {                                                             //mise en place du bouton et création des fichiers
        const file = checkpointCsvInput.files[0];                                                                           //mise en place du bouton et création des fichiers
        if (!file) return;

        let imported;
        try {
            imported = parseCheckpointCsv(await file.text());
        } catch (error) {
            alert(`Import CSV impossible : ${error.message}`);
            checkpointCsvInput.value = '';
            return;
        }

        if (checkpoints.length && !confirm(`Remplacer les ${checkpoints.length} checkpoints actuels par les ${imported.length} du fichier CSV ?`)) {
            checkpointCsvInput.value = '';
            return;
        }

        checkpoints.splice(0, checkpoints.length, ...imported);
        renderCheckpoints();
        checkpointCsvInput.value = '';

        try {
            if (!syncCheckpointsToRobot()) {
                alert('Les checkpoints sont affichés, mais le robot n’est pas connecté : la route n’a pas été envoyée.');
            }
        } catch (error) {
            alert(`Les checkpoints sont affichés, mais leur envoi au robot a échoué : ${error.message}`);
        }
    });

    document.getElementById('clearCheckpoints').addEventListener('click', () => {
        checkpoints.length = 0;
        renderCheckpoints();
        if (gnssSocket && gnssSocket.readyState === WebSocket.OPEN) {
            gnssSocket.send(JSON.stringify({ action: "clear_route" }));
        }
    });

    downloadCsv.addEventListener('click', () => {
        const header = ['#', 'HEURE', 'LATITUDE', 'LONGITUDE', 'ALTITUDE (m)'];
        const rows = points.slice().reverse().map(point => [
            point.id,
            point.time.toISOString(),
            point.lat,
            point.lon,
            Number.isFinite(point.altitude) ? point.altitude : ''
        ]);
        const csv = [header, ...rows].map(row => row.join(';')).join('\r\n');
        const blob = new Blob(['\uFEFF', csv], { type: 'text/csv;charset=utf-8' });
        const url = URL.createObjectURL(blob);
        const link = document.createElement('a');
        const timestamp = new Date().toISOString().replace(/[:.]/g, '-');
        link.href = url;
        link.download = `coordonnees_gnss_${timestamp}.csv`;
        link.click();
        setTimeout(() => URL.revokeObjectURL(url), 0);
    });

    function addPoint() {
        const point = { id: points.length + 1, time: new Date(), lat: position.lat, lon: position.lon, altitude };
        points.unshift(point);
        const row = document.createElement('tr');
        row.innerHTML = `<td>${point.id}</td><td>${point.time.toLocaleTimeString('fr-FR')}</td><td>${point.lat.toFixed(6)}</td><td>${point.lon.toFixed(6)}</td><td>${Number.isFinite(point.altitude) ? point.altitude.toFixed(1) : '—'}</td>`;
        csvRows.prepend(row);
        while (csvRows.children.length > 100) csvRows.lastElementChild.remove();
        emptyRows.hidden = true;
        document.getElementById('pointCount').textContent = String(points.length).padStart(2, '0');
        
        // Vérification du rayon d'atteinte de 1,50 m pour valider le checkpoint
        checkpoints.forEach(cp => {
            if (!cp.reached) {
                const dLat = (position.lat - cp.lat) * 111320;
                const dLon = (position.lon - cp.lon) * 111320 * Math.cos(cp.lat * Math.PI / 180);
                const dist = Math.hypot(dLat, dLon);
                if (dist <= 1.5) {
                    cp.reached = true;
                    renderCheckpoints();
                }
            }
        });
    }

    function setGnssStatus(online, message) {
        document.getElementById('gnssStatusText').textContent = message;
        document.getElementById('gnssStatus').classList.toggle('offline', !online);
        document.getElementById('gnssDot').style.background = online ? '#388c57' : '#d2913b';
    }

    function handleGnssMessage(message) {
        if (!message) return;
        if (message.type === 'system_stats') {
            const cpuPercent = Number(message.cpu_percent);
            const ramPercent = Number(message.ram_percent);
            if (Number.isFinite(cpuPercent) && cpuPercent >= 0 && cpuPercent <= 100) {
                document.getElementById('cpuPercent').textContent = cpuPercent.toFixed(1);
            }
            if (Number.isFinite(ramPercent) && ramPercent >= 0 && ramPercent <= 100) {
                document.getElementById('ramPercent').textContent = ramPercent.toFixed(1);
            }
            return;
        }
        if (message.type !== 'gnss_update') return;
        const lat = Number(message.lat);
        const lon = Number(message.lng);
        if (!Number.isFinite(lat) || !Number.isFinite(lon)) return;

        validPositionCount++;
        position = { lat, lon };
        if (Number.isFinite(Number(message.altitude))) altitude = Number(message.altitude);

        document.getElementById('mapCoordinate').textContent = `${lat.toFixed(6)}° N · ${lon.toFixed(6)}° E`;
        
        if (!progMode) {
            const key = `${lat.toFixed(7)},${lon.toFixed(7)}`;
            if (key !== lastGnssPointKey) {
                lastGnssPointKey = key;
                routeCoordinates.push([lat, lon]);
                pushPoint3d(lat, lon, altitude);
                renderPlot3d(track3d.x.length === 1);
                addPoint();
            }
            updateMap();
        }
        setGnssStatus(true, `GNSS · Mode ${message.mode}`);
    }

    function connectGnssWebSocket() {
        const scheme = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
        const url = `${scheme}//${window.location.hostname || 'localhost'}:9002`;
        gnssSocket = new WebSocket(url, 'robot-protocol');
        gnssSocket.onmessage = event => {
            try {
                handleGnssMessage(JSON.parse(event.data));
            } catch (error) {
                console.error('Erreur lors du traitement d’un message WebSocket :', error);
            }
        };
        gnssSocket.onclose = () => setTimeout(connectGnssWebSocket, 2000);
    }

    document.getElementById('manualMode').addEventListener('change', event => {
        manual = event.target.checked;
        document.querySelectorAll('.direction').forEach(b => b.disabled = !manual);
    });

    document.querySelectorAll('.direction').forEach(button => {
        const dir = button.dataset.direction;
        const mapped = dir === 'up' ? 'AV' : dir === 'down' ? 'AR' : dir === 'left' ? 'G' : 'D';
        button.addEventListener('mousedown', () => manual && gnssSocket.send(JSON.stringify({action:"manual_move", direction:mapped})));
        button.addEventListener('mouseup', () => manual && gnssSocket.send(JSON.stringify({action:"manual_move", direction:"STOP"})));
    });

    document.getElementById('centerMap').addEventListener('click', () => leafletMap.setView([position.lat, position.lon], 17));
    renderPlot3d(true);
    connectGnssWebSocket();
})();