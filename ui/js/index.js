class Canvas {
  constructor() {
    this.isConnected = false;
    this.reconnectAttempts = 0;
    this.maxReconnectAttempts = 5;
    this.reconnectDelay = 2000;

    this.scene = null;
    this.camera = null;
    this.renderer = null;
    this.eventSource = null;

    this.spatialDistribution = 0;
    this.distributionBounds = {
      minX: -50,
      maxX: 50,
      minY: -50,
      maxY: 50,
      minZ: 0,
      maxZ: 0,
    };

    this.raycaster = new THREE.Raycaster();
    this.mouse = new THREE.Vector2();

    this.settings = {
      pointSize: 0.5,
      //maxPoints: 20000,
      //visualMode: '2d',
      //autoRotate: false,
      enableStats: true,
      //enableFade: true,
      //fadeSpeed: 0.02,
      //historyTime: 5,
      serverUrl: 'http://localhost:5000',
      
      // skaliert die LiDAR Daten für bessere Sichtbarkeit, 1 = 1:1, 5 = 5x vergrößert
      lidarScale: 5,
      // Offset in radians, um die Ausrichtung des Roboters zu korrigieren (z.B. wenn die LiDAR nicht genau nach vorne zeigt)
      headingOffset: 0,
      // Größe der Map-Zellen in Metern (wird mit lidarScale multipliziert), kleinere Werte = höhere Auflösung aber mehr Zellen
      mapResolution: 0.2,
      // Zeit in ms, wie oft die Map-Visualisierung aktualisiert wird, kleinere Werte = flüssiger aber höherer CPU-Verbrauch
      mapUpdateIntervalMs: 300,
      // Schrittweite für die LiDAR-Beams bei der Map-Erstellung, 1 = alle Beams, 2 = jeder zweite Beam, etc. (größere Werte = schnellere Map aber gröbere Darstellung)
      mapBeamStep: 2,
      // Schrittweite für die Punkte entlang der LiDAR-Beams bei der Map-Erstellung, 0.1 = alle 10 Einheiten ein Punkt,
      mapRayStep: 2,
      // Höhe der Wände in der Map-Visualisierung in Metern, 0.15 = 15 Einheiten hohe Wände
      wallHeight: 0.15,
      // Anzahl der LiDAR-Beam-Hits, die benötigt wird, damit eine Map-Zelle als "besetzt" gilt, kleinere Werte = empfindlichere Map aber mehr Rauschen
      occupiedThreshold: 3,

      
      uiVisible: true,
      //showUwbAnchors: true,
      //uwbOpacity: 0.3,
    };

    // Lade Konfiguration aus globaler Variable, falls vorhanden
    const runtimeConfig = window.GPSNO_CONFIG || {};
    if (runtimeConfig.serverUrl) {
      this.settings.serverUrl = runtimeConfig.serverUrl;
    }
    if (Number.isFinite(runtimeConfig.lidarScale)) {
      this.settings.lidarScale = runtimeConfig.lidarScale;
    }
    if (Number.isFinite(runtimeConfig.headingOffset)) {
      this.settings.headingOffset = runtimeConfig.headingOffset;
    }
    if (Number.isFinite(runtimeConfig.mapResolution)) {
      this.settings.mapResolution = runtimeConfig.mapResolution;
    }
    if (Number.isFinite(runtimeConfig.mapUpdateIntervalMs)) {
      this.settings.mapUpdateIntervalMs = runtimeConfig.mapUpdateIntervalMs;
    }
    if (Number.isFinite(runtimeConfig.mapBeamStep)) {
      this.settings.mapBeamStep = runtimeConfig.mapBeamStep;
    }
    if (Number.isFinite(runtimeConfig.mapRayStep)) {
      this.settings.mapRayStep = runtimeConfig.mapRayStep;
    }
    if (Number.isFinite(runtimeConfig.wallHeight)) {
      this.settings.wallHeight = runtimeConfig.wallHeight;
    }
    if (Number.isFinite(runtimeConfig.occupiedThreshold)) {
      this.settings.occupiedThreshold = runtimeConfig.occupiedThreshold;
    }

    this.stats = {
      //scan2dCount: 0,
      //pointcloudCount: 0,
      //heartbeatCount: 0,
      lastFpsTime: 0,
      frameCount: 0,
      fps: 0,
      lastMessageTime: 0,
      latency: 0,
    };

    this.uwbGroup = new THREE.Group();
    this.lidarGroup = new THREE.Group();
    this.robotGroup = new THREE.Group();
    this.multiRobotGroup = new THREE.Group();
    this.mapGroup = new THREE.Group();
    this.lidarPoints = null;
    this.lidarHistoryPositions = [];
    this.maxLidarHistoryPoints = 50000;
    this.lidarMaterial = new THREE.PointsMaterial({
      color: 0x00aaff,
      size: this.settings.pointSize,
      sizeAttenuation: true,
    });
    this.robotPose = {
      x: 0,
      y: 0,
      z: 0,
      yaw: 0,
    };
    this.robotStates = new Map();
    this.robotMarkers = new Map();
    this.activeRobotId = null;
    this.selectedRobotId = null;
    this.isRobotSidebarOpen = false;
    this.teleopTimer = null;
    this.joystickLinear = 0;
    this.joystickAngular = 0;
    this.joystickActivePointerId = null;
    this.mapCells = new Map();
    this.mapFreeInstances = null;
    this.mapOccupiedInstances = null;
    this.maxMapInstances = 200000;
    this._mapDummy = new THREE.Object3D();
    this.lastMapUpdate = 0;
    this.mapDirty = false;
    this.measurements = {};
    this.stations = [];
    this.stationPositions = {};
    /*
    {
        id: 'A1',
        position: [10, 0, 10],
        radius: 15,
        color: 0x00ff00,
        name: 'Anker 1',
        status: 'Online',
        signalStrength: -42,
        devicesInRange: 3,
        lastSeen: new Date(),
      },
    */

    this.init();
    this.setupEventListeners();
    this._initMapDB();
  }

  // IndexedDB for storing the Map data locally
  // IndexedDB wird verwendet, um die Kartendaten lokal im Browser zu speichern, damit sie auch nach einem Neuladen der Seite erhalten bleiben.

  _initMapDB() {
    const req = indexedDB.open('gpsno_map', 1);
    req.onupgradeneeded = (e) => {
      const db = e.target.result;
      if (!db.objectStoreNames.contains('state')) {
        db.createObjectStore('state');
      }
    };
    req.onsuccess = (e) => {
      this._db = e.target.result;
      this._loadMap();
    };
    req.onerror = (e) => console.warn('IndexedDB failed to start =(', e);

    // save every 30 s
    window.addEventListener('beforeunload', () => this._saveMap());
    this._saveInterval = setInterval(() => {
      if (this.mapCells.size > 0) this._saveMap(); 
    },
     30000);
  }

  // This method is responsible for saving the Map data to IndexedDB whenever there are updates or when the user leaves the page
  // 
  _saveMap() {
    if (!this._db || this.mapCells.size === 0) return;
    try {
      const tx = this._db.transaction('state', 'readwrite');
      const store = tx.objectStore('state');
      const data = [];
      for (const [key, cell] of this.mapCells) {
        data.push([key, cell.hits, cell.misses]);
      }
      store.put(data, 'mapCells');
      tx.oncomplete = () => console.log(`Map saved (${data.length} cells)`);
    } catch (err) {
      console.warn('Map save failed', err);
    }
  }

  // This Method is responsible for loading the Map data from the IndexedDB when application starts/refreshes
  // Diese Methode ist verantwortlich für das Laden der Kartendaten aus der IndexedDB, 
  // wenn die Anwendung gestartet oder aktualisiert wird. Dadurch bleibt die Karte auch nach einem Refresh der Seite erhalten
  _loadMap() {
    if (!this._db) return;
    const tx = this._db.transaction('state', 'readonly');
    const store = tx.objectStore('state');
    const req = store.get('mapCells');
    req.onsuccess = (e) => {
      const data = e.target.result;
      if (!Array.isArray(data) || data.length === 0) return;
      this.mapCells.clear();
      for (const entry of data) {
        this.mapCells.set(entry[0], { hits: entry[1], misses: entry[2] });
      }
      this.mapDirty = true;
      this.lastMapUpdate = 0; 
      this.updateMapVisuals();
      console.log(`Map loaded with (${this.mapCells.size} cells)`);
      const el = document.getElementById('map-cells');
      if (el) el.textContent = this.mapCells.size;
    };
  }

  // This Method is responsible for exporting the generated Map in a image file
  // Diese Methode ist verantwortlich für den Export der generierten Karte in eine Bilddatei
  exportMapImage() {
    if (this.mapCells.size === 0) { alert('No map data to export.'); return; }

    const resolution = this.settings.mapResolution * this.settings.lidarScale;
    let minX = Infinity, maxX = -Infinity, minZ = Infinity, maxZ = -Infinity;

    for (const key of this.mapCells.keys()) {
      const [cx, cz] = key.split(',').map(Number);
      const wx = (cx + 0.5) * resolution;
      const wz = (cz + 0.5) * resolution;
      if (wx < minX) minX = wx;
      if (wx > maxX) maxX = wx;
      if (wz < minZ) minZ = wz;
      if (wz > maxZ) maxZ = wz;
    }

    const pad = Math.max(2, (maxX - minX) * 0.08);
    minX -= pad; maxX += pad; minZ -= pad; maxZ += pad;

    const w = maxX - minX;
    const d = maxZ - minZ;
    const cx = (minX + maxX) / 2;
    const cz = (minZ + maxZ) / 2;
    const aspect = w / d;

    // Orthographic top-down camera
    const cam = new THREE.OrthographicCamera(
      -w / 2, w / 2, d / 2, -d / 2, 0.1, 500
    );
    cam.position.set(cx, 200, cz);
    cam.lookAt(cx, 0, cz);
    cam.updateProjectionMatrix();

    // Render at high resolution
    const saved = new THREE.Vector2();
    this.renderer.getSize(saved);
    const maxPx = 4096;
    const outW = aspect >= 1 ? maxPx : Math.round(maxPx * aspect);
    const outH = aspect >= 1 ? Math.round(maxPx / aspect) : maxPx;
    this.renderer.setSize(outW, outH);
    this.renderer.render(this.scene, cam);

    // Download
    const url = this.renderer.domElement.toDataURL('image/png');
    const a = document.createElement('a');
    a.download = `map-${new Date().toISOString().slice(0,19).replace(/[:T]/g, '-')}.png`;
    a.href = url;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);

    // Restore
    this.renderer.setSize(saved.x, saved.y);
  }

  init() {
    const canvasContainer = document.getElementById('canvas');

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x111111);

    this.camera = new THREE.PerspectiveCamera(
      75,
      window.innerWidth / window.innerHeight,
      0.1,
      1000
    );
    this.camera.position.set(0, 20, 30);
    this.camera.lookAt(0, 0, 0);

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setSize(window.innerWidth, window.innerHeight);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    canvasContainer.appendChild(this.renderer.domElement);

    this.setupCameraControls();
    this.setupLighting();
    this.setupGrid();

    this.scene.add(this.uwbGroup);
    this.scene.add(this.lidarGroup);
    this.scene.add(this.robotGroup);
    this.scene.add(this.multiRobotGroup);
    this.scene.add(this.mapGroup);

    this.createRobotMarker();
    this.setupMapLayer();
    const exportBtn = document.getElementById('export-map-btn');
    if (exportBtn) exportBtn.addEventListener('click', () => this.exportMapImage());
    const clearBtn = document.getElementById('clear-map-btn');
    if (clearBtn) clearBtn.addEventListener('click', () => {
      if (confirm('Do you want to clear the map? this is irreversible')) this.clearMap();
    });

    this.animate();
  }

  setupCameraControls() {
    let isMouseDown = false;
    let mouseButton = 0;
    let lastMouseX = 0;
    let lastMouseY = 0;
    let downMouseX = 0;
    let downMouseY = 0;
    let cameraDistance = 35;
    let cameraAngleX = 0.5;
    let cameraAngleY = 0.5;

    this.keys = {
      w: false,
      a: false,
      s: false,
      d: false,
      shift: false,
      space: false,
    };

    this.cameraSpeed = 0.5;
    this.cameraPosition = { x: 0, y: 20, z: 30 };
    this.cameraTarget = { x: 0, y: 0, z: 0 };

    const canvas = this.renderer.domElement;

    canvas.addEventListener('mousedown', (e) => {
      isMouseDown = true;
      mouseButton = e.button;
      lastMouseX = e.clientX;
      lastMouseY = e.clientY;
      downMouseX = e.clientX;
      downMouseY = e.clientY;
    });

    canvas.addEventListener('mouseup', (e) => {
      const moved = Math.hypot(e.clientX - downMouseX, e.clientY - downMouseY);
      if (mouseButton === 0 && moved < 5) {
        const robotId = this.pickRobotAtScreenPosition(e.clientX, e.clientY);
        if (robotId) {
          this.setActiveRobot(robotId, true);
        }
      }
      isMouseDown = false;
    });

    canvas.addEventListener('mousemove', (e) => {
      this.mouse.x = (e.clientX / window.innerWidth) * 2 - 1;
      this.mouse.y = -(e.clientY / window.innerHeight) * 2 + 1;

      if (!isMouseDown) return;

      const deltaX = e.clientX - lastMouseX;
      const deltaY = e.clientY - lastMouseY;

      if (mouseButton === 0) {
        cameraAngleY -= deltaX * 0.01;
        cameraAngleX -= deltaY * 0.01;
        cameraAngleX = Math.max(
          -Math.PI / 2,
          Math.min(Math.PI / 2, cameraAngleX)
        );

        this.updateCameraRotation(cameraAngleX, cameraAngleY);
      }

      lastMouseX = e.clientX;
      lastMouseY = e.clientY;
    });

    canvas.addEventListener('wheel', (e) => {
      e.preventDefault();

      const forward = this.getCameraForward();
      const moveDistance = e.deltaY * 0.01;

      this.cameraPosition.x += forward.x * moveDistance;
      this.cameraPosition.y += forward.y * moveDistance;
      this.cameraPosition.z += forward.z * moveDistance;

      this.updateCameraPosition();
    });

    document.addEventListener('keydown', (e) => {
      const key = e.key.toLowerCase();
      if (key in this.keys) {
        this.keys[key] = true;
        e.preventDefault();
      }
      if (e.code === 'ShiftLeft' || e.code === 'ShiftRight') {
        this.keys.shift = true;
        e.preventDefault();
      }
      if (e.code === 'Space') {
        this.keys.space = true;
        e.preventDefault();
      }
    });

    document.addEventListener('keyup', (e) => {
      const key = e.key.toLowerCase();
      if (key in this.keys) {
        this.keys[key] = false;
      }
      if (e.code === 'ShiftLeft' || e.code === 'ShiftRight') {
        this.keys.shift = false;
      }
      if (e.code === 'Space') {
        this.keys.space = false;
      }
    });

    this.updateCameraMovement = () => {
      const speed = this.cameraSpeed;
      const forward = this.getCameraForward();
      const right = this.getCameraRight();

      if (this.keys.w) {
        this.cameraPosition.x += forward.x * speed;
        this.cameraPosition.y += forward.y * speed;
        this.cameraPosition.z += forward.z * speed;
      }
      if (this.keys.s) {
        this.cameraPosition.x -= forward.x * speed;
        this.cameraPosition.y -= forward.y * speed;
        this.cameraPosition.z -= forward.z * speed;
      }
      if (this.keys.a) {
        this.cameraPosition.x -= right.x * speed;
        this.cameraPosition.y -= right.y * speed;
        this.cameraPosition.z -= right.z * speed;
      }
      if (this.keys.d) {
        this.cameraPosition.x += right.x * speed;
        this.cameraPosition.y += right.y * speed;
        this.cameraPosition.z += right.z * speed;
      }

      if (this.keys.space) {
        this.cameraPosition.y += speed;
      }
      if (this.keys.shift) {
        this.cameraPosition.y -= speed;
      }

      this.updateCameraPosition();
    };

    this.getCameraForward = () => {
      const forward = new THREE.Vector3(0, 0, -1);
      forward.applyQuaternion(this.camera.quaternion);
      return forward;
    };

    this.getCameraRight = () => {
      const right = new THREE.Vector3(1, 0, 0);
      right.applyQuaternion(this.camera.quaternion);
      return right;
    };

    this.updateCameraPosition = () => {
      this.camera.position.set(
        this.cameraPosition.x,
        this.cameraPosition.y,
        this.cameraPosition.z
      );
    };

    this.updateCameraRotation = (angleX, angleY) => {
      const lookDirection = {
        x: Math.cos(angleX) * Math.cos(angleY),
        y: Math.sin(angleX),
        z: Math.cos(angleX) * Math.sin(angleY),
      };

      this.cameraTarget.x = this.cameraPosition.x + lookDirection.x;
      this.cameraTarget.y = this.cameraPosition.y + lookDirection.y;
      this.cameraTarget.z = this.cameraPosition.z + lookDirection.z;

      this.camera.lookAt(
        this.cameraTarget.x,
        this.cameraTarget.y,
        this.cameraTarget.z
      );
    };

    this.updateCameraPosition = (distance, angleX, angleY) => {
      if (distance !== undefined) {
        this.cameraPosition.x = distance * Math.cos(angleX) * Math.cos(angleY);
        this.cameraPosition.y = distance * Math.sin(angleX);
        this.cameraPosition.z = distance * Math.cos(angleX) * Math.sin(angleY);
        this.camera.position.set(
          this.cameraPosition.x,
          this.cameraPosition.y,
          this.cameraPosition.z
        );
        this.camera.lookAt(0, 0, 0);
      } else {
        this.camera.position.set(
          this.cameraPosition.x,
          this.cameraPosition.y,
          this.cameraPosition.z
        );
      }
    };

    this.updateCameraPosition();
  }

  setupLighting() {
    const ambientLight = new THREE.AmbientLight(0x404040, 0.6);
    this.scene.add(ambientLight);

    const directionalLight = new THREE.DirectionalLight(0xffffff, 0.8);
    directionalLight.position.set(50, 50, 50);
    directionalLight.castShadow = true;
    directionalLight.shadow.mapSize.width = 2048;
    directionalLight.shadow.mapSize.height = 2048;
    this.scene.add(directionalLight);

    const pointLight = new THREE.PointLight(0x00ff88, 0.3, 100);
    pointLight.position.set(0, 10, 0);
    this.scene.add(pointLight);
  }

  setupGrid() {
    this.gridHelper = new THREE.GridHelper(200, 100, 0x444444, 0x222222);
    this.scene.add(this.gridHelper);

    this.axesHelper = new THREE.AxesHelper(5);
    this.scene.add(this.axesHelper);
  }

  setupEventListeners() {
    const listEl = document.getElementById('robot-list');
    if (listEl) {
      listEl.addEventListener('click', (event) => {
        const row = event.target.closest('.robot-row');
        if (!row || !row.dataset.robotId) {
          return;
        }
        this.setActiveRobot(row.dataset.robotId, true);
      });
    }

    const sidebarClose = document.getElementById('robot-detail-close');
    if (sidebarClose) {
      sidebarClose.addEventListener('click', () => {
        this.setRobotSidebarVisible(false);
      });
    }

    this.setupTeleopControls();

    const taskForm = document.getElementById('robot-task-form');
    if (taskForm) {
      taskForm.addEventListener('submit', (event) => {
        event.preventDefault();
        this.submitTaskFromUI();
      });
    }

    setTimeout(() => this.connectToSSE(), 1000);
  }

  animate() {
    requestAnimationFrame(() => this.animate());

    //this.updateHistory();
    this.updateCameraMovement();

    if (this.settings.enableStats) {
      this.stats.frameCount++;
      const now = Date.now();
      if (now - this.stats.lastFpsTime >= 1000) {
        this.stats.fps = this.stats.frameCount;
        this.stats.frameCount = 0;
        this.stats.lastFpsTime = now;
        document.getElementById('fps').textContent = this.stats.fps;

        const mapEl = document.getElementById('map-cells');
        if (mapEl) {
          mapEl.textContent = this.mapCells ? this.mapCells.size : 0;
        }
      }
    }

    this.renderer.render(this.scene, this.camera);
  }

  resetCamera() {
    this.cameraPosition = { x: 0, y: 20, z: 30 };
    this.cameraTarget = { x: 0, y: 0, z: 0 };
    this.camera.position.set(
      this.cameraPosition.x,
      this.cameraPosition.y,
      this.cameraPosition.z
    );
    this.camera.lookAt(
      this.cameraTarget.x,
      this.cameraTarget.y,
      this.cameraTarget.z
    );
    console.log('Kamera zurückgesetzt');
  }

  setCameraSpeed(speed) {
    this.cameraSpeed = Math.max(0.1, Math.min(5.0, speed));
    console.log(`Kamera-Geschwindigkeit: ${this.cameraSpeed}`);
  }

  // Handle incoming data streams from the server and route telemetry/Lidar to update functions
  // Eingehende Datenströme vom Server verarbeiten und Telemetrie/Lidar an Update-Funktionen weiterleiten
  handleSSEMessage(message) {
    const now = Date.now();
    this.stats.latency = now - message.timestamp * 1000;
    this.stats.lastMessageTime = now;

    if (this.settings.enableStats) {
      document.getElementById('latency').textContent = `${Math.round(
        this.stats.latency
      )}ms`;
    }

    try {
      const parsedData = this.parseMessageData(message.data);
      const robotId = this.extractRobotIdFromTopic(message.topic, parsedData);

      if (message.topic.endsWith('/telemetry/pose')) {
        const posePayload = this.extractTelemetryPayload(parsedData, 'POSE');
        if (posePayload) {
          this.updateRobotPose(posePayload, robotId);
        } else if (parsedData && parsedData.position && parsedData.orientation) {
          this.updateRobotPose(parsedData, robotId);
        }
        return;
      }

      if (message.topic.endsWith('/telemetry/scan')) {
        const lidarPayload =
          this.extractTelemetryPayload(parsedData, 'LIDAR') ||
          this.extractTelemetryPayload(parsedData, 'LASER_SCAN') ||
          (parsedData && Array.isArray(parsedData.ranges) ? parsedData : null);
        if (lidarPayload) {
          this.renderLidarScan(lidarPayload, robotId);
        }
        return;
      }

      if (message.topic.endsWith('/robots_state') || message.topic.includes('/robots/') && message.topic.endsWith('/state')) {
        if (parsedData && parsedData.type === 'robot_state') {
          const swarmPose = {
            position: {
              x: parsedData.x || parsedData.pose?.x || 0,
              y: parsedData.y || parsedData.pose?.y || 0,
              z: 0,
            },
            orientation: {
              x: 0,
              y: 0,
              z: 0,
              w: 1,
            },
            yaw: parsedData.yaw || parsedData.pose?.yaw || 0,
          };
          const swarmMeta = {
            status: String(parsedData.status || 'active'),
            capabilities: Array.isArray(parsedData.capabilities)
              ? parsedData.capabilities.map((entry) => String(entry))
              : [],
            currentTask: String(parsedData.current_task || ''),
            linearX: Number(parsedData.linear_x || parsedData.velocity?.linear_x || 0),
            angularZ: Number(parsedData.angular_z || parsedData.velocity?.angular_z || 0),
          };
          this.updateRobotPose(swarmPose, robotId, swarmMeta);
        }
        return;
      }

      if (message.topic.endsWith('/robots_lidar') || message.topic.includes('/robots/') && message.topic.endsWith('/lidar')) {
        if (
          parsedData &&
          (
            (parsedData.type === 'robot_lidar' && parsedData.scan) ||
            (parsedData.type === 'robot_lidar' && Array.isArray(parsedData.ranges))
          )
        ) {
          const lidarRobotId = String(parsedData.source || robotId || 'robot-default');
          const scanPayload = parsedData.scan || parsedData;
          this.renderLidarScan(scanPayload, lidarRobotId);
        }
        return;
      }

      if (message.topic.endsWith('/telemetry/map_image')) {
        const snapPayload = this.extractTelemetryPayload(parsedData, 'MAP_SNAPSHOT');
        if (snapPayload && snapPayload.data) {
          const img = document.getElementById('minimap-img');
          if (img) {
            img.src = `data:${snapPayload.mime || 'image/png'};base64,${snapPayload.data}`;
          }
        }
        return;
      }

      if (message.topic.startsWith('gpsno/v2/test/uwb')) {
        const topicAfterUwb = message.topic.split('/uwb/')[1];
        if (topicAfterUwb.startsWith('stations/')) {
          this.addStation(parsedData);
        } else if (topicAfterUwb.startsWith('measurements/')) {
          this.addMeasurement(parsedData);
        } else {
          console.log('Unknown UWB topic:', message.topic);
        }
      } else {
        switch (message.topic) {
          case 'gpsno/v2/test/lidar/2d':
            this.renderLidarScan(parsedData);
            break;
          case 'gpsno/v2/test/lidar/3d':
            console.log('Processing 3D point cloud:', Object.keys(parsedData));
            //this.add3DPointcloud(parsedData);
            break;
          case 'gpsno/v2/test/lidar/status':
            console.log('LiDAR Status:', parsedData);
            break;
          case 'heartbeat':
            if (this.stats.heartbeatCount !== undefined) {
              this.stats.heartbeatCount++;
            }
            //document.getElementById('heartbeatCount').textContent = this.stats.heartbeatCount;
            break;
          default:
            console.log('Unknown message:', message.topic, parsedData);
        }
      }
    } catch (error) {
      console.error('Error parsing SSE data:', error, message);
    }
  }

  // Safely parse incoming message data; sanitise non-finite values (Infinity, NaN) to avoid JSON errors
  // Eingehende Nachrichtendaten sicher parsen; nicht-endliche Werte (Infinity, NaN) bereinigen, um JSON-Fehler zu vermeiden
  parseMessageData(data) {
    if (typeof data !== 'string') {
      return data;
    }

    const trimmed = data.trim();
    if (!trimmed) {
      return null;
    }

    const firstChar = trimmed[0];
    if (firstChar === '{' || firstChar === '[') {
      const sanitized = trimmed
        .replace(/\b-Infinity\b/gi, 'null')
        .replace(/\bInfinity\b/gi, 'null')
        .replace(/\bNaN\b/gi, 'null')
        .replace(/\b-?inf\b/gi, 'null');
      return JSON.parse(sanitized);
    }

    return trimmed;
  }

  // Extract a specific payload entry (e.g. POSE, LIDAR) from the telemetry envelope array
  // Einen bestimmten Payload-Eintrag (z.B. POSE, LIDAR) aus dem Telemetrie-Envelope-Array extrahieren
  extractTelemetryPayload(message, payloadType) {
    if (!message || !Array.isArray(message.payload)) {
      return null;
    }
    const match = message.payload.find((entry) => entry.type === payloadType);
    return match ? match.value : null;
  }

  extractRobotIdFromTopic(topic, payload) {
    if (typeof topic === 'string') {
      const stationMatch = topic.match(/\/stations\/([^/]+)\/telemetry\//);
      if (stationMatch && stationMatch[1]) {
        return stationMatch[1];
      }
    }

    if (payload && typeof payload.source === 'string' && payload.source.trim()) {
      return payload.source.trim();
    }

    return 'robot-default';
  }

  // Build a 3D robot model (yellow body + orange heading indicator) to show position and orientation
  // 3D-Robotermodell erstellen (gelber Körper + orangener Richtungsanzeiger) zur Darstellung von Position und Ausrichtung
  createRobotMarker() {
    const bodyGeometry = new THREE.BoxGeometry(1.0, 0.35, 0.6);
    const bodyMaterial = new THREE.MeshLambertMaterial({
      color: 0xffcc00,
      emissive: 0x332200,
      emissiveIntensity: 0.35,
    });
    const body = new THREE.Mesh(bodyGeometry, bodyMaterial);
    body.position.set(0, 0.175, 0);

    const headingGeometry = new THREE.BoxGeometry(0.25, 0.2, 0.4);
    const headingMaterial = new THREE.MeshLambertMaterial({
      color: 0xff8800,
      emissive: 0x331100,
      emissiveIntensity: 0.35,
    });
    const heading = new THREE.Mesh(headingGeometry, headingMaterial);
    heading.position.set(0.65, 0.2, 0);

    this.robotGroup.add(body);
    this.robotGroup.add(heading);
  }

  createRobotInstanceMarker(robotId) {
    const group = new THREE.Group();
    group.userData.robotId = robotId;
    const color = this.colorForRobot(robotId);

    const bodyGeometry = new THREE.BoxGeometry(0.7, 0.22, 0.45);
    const bodyMaterial = new THREE.MeshLambertMaterial({
      color,
      emissive: color,
      emissiveIntensity: 0.2,
    });
    const body = new THREE.Mesh(bodyGeometry, bodyMaterial);
    body.position.set(0, 0.11, 0);

    const headingGeometry = new THREE.BoxGeometry(0.2, 0.16, 0.28);
    const headingMaterial = new THREE.MeshLambertMaterial({
      color: 0xffffff,
      emissive: 0x333333,
      emissiveIntensity: 0.3,
    });
    const heading = new THREE.Mesh(headingGeometry, headingMaterial);
    heading.position.set(0.38, 0.13, 0);

    group.add(body);
    group.add(heading);
    this.multiRobotGroup.add(group);
    this.robotMarkers.set(robotId, group);
    return group;
  }

  colorForRobot(robotId) {
    let hash = 0;
    for (let i = 0; i < robotId.length; i++) {
      hash = (hash * 31 + robotId.charCodeAt(i)) >>> 0;
    }
    const palette = [0x4fd1ff, 0x7dff8f, 0xffd34f, 0xff7f7f, 0xbf8cff, 0x7ff0d1];
    return palette[hash % palette.length];
  }

  setActiveRobot(robotId, selectRobot = false) {
    const state = this.robotStates.get(robotId);
    if (!state) {
      return;
    }
    const shouldToggleClose = selectRobot && this.selectedRobotId === robotId && this.isRobotSidebarOpen;
    this.activeRobotId = robotId;
    if (selectRobot || !this.selectedRobotId) {
      this.selectedRobotId = robotId;
    }
    if (selectRobot) {
      this.setRobotSidebarVisible(!shouldToggleClose);
    }
    this.robotPose = {
      x: state.x,
      y: state.y,
      z: state.z,
      yaw: state.yaw,
    };

    const scale = this.settings.lidarScale;
    const worldX = this.robotPose.x * scale;
    const worldZ = this.robotPose.y * scale;
    this.robotGroup.position.set(worldX, 0, worldZ);
    this.robotGroup.rotation.set(0, -(this.robotPose.yaw + this.settings.headingOffset), 0);
    this.updateRobotListUI();
    this.updateSelectedRobotPanel();
  }

  setRobotSidebarVisible(isVisible) {
    this.isRobotSidebarOpen = Boolean(isVisible);
    if (!this.isRobotSidebarOpen) {
      this.stopTeleopHold();
      this.resetJoystick();
    }
    const panel = document.getElementById('robot-detail-panel');
    if (!panel) {
      return;
    }
    panel.classList.toggle('is-hidden', !this.isRobotSidebarOpen);
  }

  updateRobotListUI() {
    const countEl = document.getElementById('robot-count');
    if (countEl) {
      countEl.textContent = String(this.robotStates.size);
    }

    const listEl = document.getElementById('robot-list');
    if (!listEl) {
      return;
    }

    const rows = [];
    const robotIds = Array.from(this.robotStates.keys()).sort();
    for (const robotId of robotIds) {
      const state = this.robotStates.get(robotId);
      if (!state) {
        continue;
      }
      const isSelected = this.selectedRobotId === robotId;
      rows.push(
        `<button class="robot-row ${isSelected ? 'is-selected' : ''}" data-robot-id="${this.escapeHtml(robotId)}"><span class="robot-id">${this.escapeHtml(robotId)}</span><span class="robot-pos">${state.x.toFixed(2)}, ${state.y.toFixed(2)}</span></button>`
      );
    }
    listEl.innerHTML = rows.join('');

    this.updateSelectedRobotPanel();
  }

  updateSelectedRobotPanel() {
    const state = this.selectedRobotId ? this.robotStates.get(this.selectedRobotId) : null;
    const idEl = document.getElementById('selected-robot-id');
    const statusEl = document.getElementById('selected-robot-status');
    const poseEl = document.getElementById('selected-robot-pose');
    const taskEl = document.getElementById('selected-robot-task');
    const capsEl = document.getElementById('selected-robot-caps');

    if (!state) {
      if (idEl) idEl.textContent = '--';
      if (statusEl) statusEl.textContent = '--';
      if (poseEl) poseEl.textContent = '--';
      if (taskEl) taskEl.textContent = '--';
      if (capsEl) capsEl.textContent = '--';
      return;
    }

    if (idEl) idEl.textContent = this.selectedRobotId;
    if (statusEl) statusEl.textContent = state.status || 'active';
    if (poseEl) {
      poseEl.textContent = `${state.x.toFixed(2)}, ${state.y.toFixed(2)}, yaw=${state.yaw.toFixed(2)}`;
    }
    if (taskEl) taskEl.textContent = state.currentTask || 'idle';
    if (capsEl) {
      capsEl.textContent = Array.isArray(state.capabilities) && state.capabilities.length > 0
        ? state.capabilities.join(', ')
        : '-';
    }
  }

  pickRobotAtScreenPosition(clientX, clientY) {
    if (!this.renderer || !this.camera || !this.multiRobotGroup) {
      return null;
    }

    const rect = this.renderer.domElement.getBoundingClientRect();
    const x = ((clientX - rect.left) / rect.width) * 2 - 1;
    const y = -((clientY - rect.top) / rect.height) * 2 + 1;

    this.raycaster.setFromCamera({ x, y }, this.camera);
    const hits = this.raycaster.intersectObjects(this.multiRobotGroup.children, true);
    if (!hits.length) {
      return null;
    }

    let node = hits[0].object;
    while (node && !node.userData?.robotId && node.parent) {
      node = node.parent;
    }
    return node && node.userData?.robotId ? String(node.userData.robotId) : null;
  }

  async submitTaskFromUI() {
    const actionEl = document.getElementById('task-action');
    const targetEl = document.getElementById('task-target');
    const capabilityEl = document.getElementById('task-required-capability');
    const dataEl = document.getElementById('task-data-json');
    const statusEl = document.getElementById('task-submit-status');

    if (!actionEl || !targetEl || !capabilityEl || !dataEl) {
      return;
    }

    const action = String(actionEl.value || '').trim();
    if (!action) {
      if (statusEl) statusEl.textContent = 'Action is required';
      return;
    }

    let target = String(targetEl.value || 'selected');
    if (target === 'selected') {
      if (!this.selectedRobotId) {
        if (statusEl) statusEl.textContent = 'Select a robot first';
        return;
      }
      target = this.selectedRobotId;
    }

    let data = {};
    const rawData = String(dataEl.value || '').trim();
    if (rawData) {
      try {
        data = JSON.parse(rawData);
      } catch (error) {
        if (statusEl) statusEl.textContent = 'Data must be valid JSON';
        return;
      }
    }

    const body = {
      action,
      target,
      required_capability: String(capabilityEl.value || '').trim(),
      data,
    };

    try {
      const response = await fetch(`${this.settings.serverUrl}/api/tasks`, {
        method: 'POST',
        headers: {
          'Content-Type': 'application/json',
        },
        body: JSON.stringify(body),
      });
      const result = await response.json();
      if (statusEl) {
        statusEl.textContent = result.message || (result.success ? 'Task sent' : 'Task send failed');
      }
    } catch (error) {
      if (statusEl) statusEl.textContent = `Task send failed: ${error}`;
    }
  }

  setupTeleopControls() {
    const stopBtn = document.getElementById('teleop-stop');
    const joystick = document.getElementById('teleop-joystick');
    const knob = document.getElementById('teleop-knob');

    if (stopBtn) {
      stopBtn.addEventListener('click', () => {
        this.stopTeleopHold();
        this.resetJoystick();
        this.sendVelocityCommand(0, 0);
      });
    }

    if (!joystick || !knob) {
      return;
    }

    const maxRadius = 44;

    const onPointerMove = (event) => {
      if (this.joystickActivePointerId !== event.pointerId) {
        return;
      }
      this.updateJoystickFromPointer(event.clientX, event.clientY, joystick, knob, maxRadius);
    };

    const onPointerUp = (event) => {
      if (this.joystickActivePointerId !== event.pointerId) {
        return;
      }
      this.joystickActivePointerId = null;
      joystick.classList.remove('is-active');
      this.resetJoystick(knob);
      this.stopTeleopHold();
      this.sendVelocityCommand(0, 0);
    };

    joystick.addEventListener('pointerdown', (event) => {
      event.preventDefault();
      this.joystickActivePointerId = event.pointerId;
      joystick.classList.add('is-active');
      this.updateJoystickFromPointer(event.clientX, event.clientY, joystick, knob, maxRadius);
      this.startTeleopHold();
    });

    window.addEventListener('pointermove', onPointerMove);
    window.addEventListener('pointerup', onPointerUp);
    window.addEventListener('pointercancel', onPointerUp);
  }

  updateJoystickFromPointer(clientX, clientY, joystick, knob, maxRadius) {
    const rect = joystick.getBoundingClientRect();
    const centerX = rect.left + rect.width / 2;
    const centerY = rect.top + rect.height / 2;

    let dx = clientX - centerX;
    let dy = clientY - centerY;
    const distance = Math.hypot(dx, dy);
    if (distance > maxRadius) {
      const factor = maxRadius / distance;
      dx *= factor;
      dy *= factor;
    }

    knob.style.left = `${50 + (dx / (rect.width / 2)) * 50}%`;
    knob.style.top = `${50 + (dy / (rect.height / 2)) * 50}%`;

    const normX = dx / maxRadius;
    const normY = -dy / maxRadius;
    this.joystickLinear = normY * Math.abs(this.readTeleopLinear());
    this.joystickAngular = -normX * Math.abs(this.readTeleopAngular());

    const linEl = document.getElementById('teleop-linear-value');
    const angEl = document.getElementById('teleop-angular-value');
    if (linEl) linEl.textContent = `lin ${this.joystickLinear.toFixed(2)}`;
    if (angEl) angEl.textContent = `ang ${this.joystickAngular.toFixed(2)}`;
  }

  resetJoystick(knob = null) {
    this.joystickLinear = 0;
    this.joystickAngular = 0;
    const knobEl = knob || document.getElementById('teleop-knob');
    if (knobEl) {
      knobEl.style.left = '50%';
      knobEl.style.top = '50%';
    }
    const linEl = document.getElementById('teleop-linear-value');
    const angEl = document.getElementById('teleop-angular-value');
    if (linEl) linEl.textContent = 'lin 0.00';
    if (angEl) angEl.textContent = 'ang 0.00';
  }

  startTeleopHold() {
    this.stopTeleopHold();
    this.sendVelocityCommand(this.joystickLinear, this.joystickAngular);
    this.teleopTimer = setInterval(() => {
      this.sendVelocityCommand(this.joystickLinear, this.joystickAngular);
    }, 150);
  }

  stopTeleopHold() {
    if (this.teleopTimer) {
      clearInterval(this.teleopTimer);
      this.teleopTimer = null;
    }
  }

  readTeleopLinear() {
    const el = document.getElementById('teleop-linear');
    return Number(el?.value || 0.2);
  }

  readTeleopAngular() {
    const el = document.getElementById('teleop-angular');
    return Number(el?.value || 0.6);
  }

  async sendVelocityCommand(linear, angular) {
    const statusEl = document.getElementById('task-submit-status');
    if (!this.selectedRobotId) {
      if (statusEl) statusEl.textContent = 'Select a robot first';
      return;
    }

    const body = {
      action: 'velocity_command',
      target: this.selectedRobotId,
      data: {
        linear: Number(linear),
        angular: Number(angular),
      },
    };

    try {
      const response = await fetch(`${this.settings.serverUrl}/api/tasks`, {
        method: 'POST',
        headers: {
          'Content-Type': 'application/json',
        },
        body: JSON.stringify(body),
      });
      const result = await response.json();
      if (statusEl) {
        if (result.success) {
          const mode = result.legacy?.success ? 'swarm+legacy' : (result.swarm?.success ? 'swarm' : 'legacy');
          statusEl.textContent = `Velocity sent (${mode})`;
        } else {
          statusEl.textContent = result.message || 'Velocity command failed';
        }
      }
    } catch (error) {
      if (statusEl) statusEl.textContent = `Velocity send failed: ${error}`;
    }
  }

  escapeHtml(value) {
    return String(value)
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;')
      .replace(/'/g, '&#39;');
  }

  // Prepare two InstancedMesh layers: flat grey tiles for free cells and dark boxes for occupied walls
  // Zwei InstancedMesh-Ebenen vorbereiten: flache graue Kacheln für freie Zellen und dunkle Boxen für belegte Wände
  setupMapLayer() {
    const res = this.settings.mapResolution * this.settings.lidarScale;
    const wallH = this.settings.wallHeight;

    // Free cells: thin flat grey tiles on the ground
    const freeGeo = new THREE.PlaneGeometry(res * 0.92, res * 0.92);
    const freeMat = new THREE.MeshBasicMaterial({
      color: 0x444444,
      transparent: true,
      opacity: 0.6,
      side: THREE.DoubleSide,
    });
    this.mapFreeInstances = new THREE.InstancedMesh(
      freeGeo,
      freeMat,
      this.maxMapInstances
    );
    this.mapFreeInstances.count = 0;
    this.mapFreeInstances.frustumCulled = false;

    // Occupied cells: thin dark wall lines
    const occGeo = new THREE.BoxGeometry(res * 0.85, wallH, res * 0.85);
    const occMat = new THREE.MeshLambertMaterial({
      color: 0x111111,
    });
    this.mapOccupiedInstances = new THREE.InstancedMesh(
      occGeo,
      occMat,
      this.maxMapInstances
    );
    this.mapOccupiedInstances.count = 0;
    this.mapOccupiedInstances.frustumCulled = false;

    this.mapGroup.add(this.mapFreeInstances);
    this.mapGroup.add(this.mapOccupiedInstances);
  }

  updateRobotPose(pose, robotId = 'robot-default', metadata = null) {
    if (!pose || !pose.position || !pose.orientation) {
      return;
    }

    const previous = this.robotStates.get(robotId) || {};
    const state = {
      x: Number(pose.position.x || 0),
      y: Number(pose.position.y || 0),
      z: Number(pose.position.z || 0),
      yaw: Number(pose.yaw || 0),
      ts: Date.now(),
      status: metadata ? String(metadata.status || 'active') : String(previous.status || 'active'),
      capabilities: metadata && Array.isArray(metadata.capabilities)
        ? metadata.capabilities
        : (Array.isArray(previous.capabilities) ? previous.capabilities : []),
      currentTask: metadata ? String(metadata.currentTask || '') : String(previous.currentTask || ''),
      linearX: metadata ? Number(metadata.linearX || 0) : Number(previous.linearX || 0),
      angularZ: metadata ? Number(metadata.angularZ || 0) : Number(previous.angularZ || 0),
    };

    this.robotStates.set(robotId, state);

    let marker = this.robotMarkers.get(robotId);
    if (!marker) {
      marker = this.createRobotInstanceMarker(robotId);
    }

    const scale = this.settings.lidarScale;
    const worldX = state.x * scale;
    const worldZ = state.y * scale;
    marker.position.set(worldX, 0, worldZ);
    marker.rotation.set(0, -(state.yaw + this.settings.headingOffset), 0);

    if (!this.activeRobotId) {
      this.activeRobotId = robotId;
      this.selectedRobotId = robotId;
    }
    if (this.activeRobotId === robotId) {
      this.robotPose = {
        x: state.x,
        y: state.y,
        z: state.z,
        yaw: state.yaw,
      };
      this.robotGroup.position.set(worldX, 0, worldZ);
      this.robotGroup.rotation.set(0, -(this.robotPose.yaw + this.settings.headingOffset), 0);
    }

    this.updateRobotListUI();
  }

  // Visualise Lidar points in 3D and trigger grid map updates via raycasting
  // Lidar-Punkte in 3D visualisieren und Rasterkarten-Updates via Raycasting auslösen
  renderLidarScan(scan, robotId = null) {
    if (!scan || !Array.isArray(scan.ranges)) {
      return;
    }

    if (robotId && this.robotStates.has(robotId)) {
      this.setActiveRobot(robotId);
    }

    const angleMin = Number(scan.angle_min || 0);
    const angleIncrement = Number(scan.angle_increment || 0);
    const rangeMin = Number.isFinite(scan.range_min) ? scan.range_min : 0;
    const rangeMax = Number.isFinite(scan.range_max) ? scan.range_max : Infinity;

    const scale = this.settings.lidarScale;
    const pose = (robotId && this.robotStates.get(robotId)) || this.robotPose;
    const baseX = (pose.x || 0) * scale;
    const baseZ = (pose.y || 0) * scale;
    const yaw = Number(pose.yaw || 0) + this.settings.headingOffset;
    const cosYaw = Math.cos(yaw);
    const sinYaw = Math.sin(yaw);

    const positions = [];
    const beamStep = Math.max(1, Math.floor(this.settings.mapBeamStep));
    for (let i = 0; i < scan.ranges.length; i++) {
      if (i % beamStep !== 0) {
        continue;
      }
      const range = scan.ranges[i];
      if (!Number.isFinite(range) || range <= rangeMin || range >= rangeMax) {
        continue;
      }
      const angle = angleMin + i * angleIncrement + this.settings.headingOffset;
      const localX = range * Math.cos(angle) * scale;
      const localZ = range * Math.sin(angle) * scale;
      const worldX = baseX + localX * cosYaw - localZ * sinYaw;
      const worldZ = baseZ + localX * sinYaw + localZ * cosYaw;
      positions.push(worldX, 0, worldZ);

      this.updateMapFromRay(baseX, baseZ, worldX, worldZ);
    }

    if (!positions.length) {
      return;
    }

    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute(
      'position',
      new THREE.Float32BufferAttribute(positions, 3)
    );
    geometry.computeBoundingSphere();

    if (this.lidarPoints) {
      this.lidarGroup.remove(this.lidarPoints);
      if (this.lidarPoints.geometry) {
        this.lidarPoints.geometry.dispose();
      }
    }

    this.lidarPoints = new THREE.Points(geometry, this.lidarMaterial);
    this.lidarGroup.add(this.lidarPoints);

    this.updateMapVisuals();
  }

  // Calculate free/occupied cells between robot and obstacle using Bresenham's line algorithm
  // Berechne freie/belegte Zellen zwischen Roboter und Hindernis mittels Bresenham-Linien-Algorithmus
  updateMapFromRay(startX, startZ, endX, endZ) {
    const resolution = this.settings.mapResolution * this.settings.lidarScale;
    if (!Number.isFinite(resolution) || resolution <= 0) {
      return;
    }

    const dx = endX - startX;
    const dz = endZ - startZ;
    const distance = Math.sqrt(dx * dx + dz * dz);
    if (distance <= 0) {
      return;
    }

    // Determine step count based on map resolution; calculate increments per step
    // Schrittanzahl basierend auf Kartenauflösung bestimmen; Inkremente pro Schritt berechnen
    const steps = Math.floor(distance / resolution);
    const stepSize = Math.max(1, Math.floor(this.settings.mapRayStep));
    const stepX = dx / steps;
    const stepZ = dz / steps;

    // Iterate along the ray slightly before the endpoint to mark area as free
    // Entlang des Strahls bis kurz vor den Endpunkt iterieren, um Bereich als frei zu markieren
    for (let i = 0; i < steps; i += stepSize) {
      const x = startX + stepX * i;
      const z = startZ + stepZ * i;
      this.markMapCell(x, z, false);
    }

    this.markMapCell(endX, endZ, true);
  }

  // Update hit/miss counters for a single grid cell; occupied cells accumulate hits, free cells decay them
  // Treffer/Fehlschuss-Zähler einer einzelnen Rasterzelle aktualisieren; belegte Zellen sammeln Treffer, freie Zellen bauen sie ab
  markMapCell(x, z, occupied) {
    const resolution = this.settings.mapResolution * this.settings.lidarScale;
    
    // Convert continuous world coordinates to discrete grid indices
    // Kontinuierliche Weltkoordinaten in diskrete Rasterindizes umwandeln
    const cx = Math.floor(x / resolution);
    const cz = Math.floor(z / resolution);
    const key = `${cx},${cz}`;

    if (!this.mapCells.has(key)) {
      this.mapCells.set(key, { hits: 0, misses: 0 });
    }

    const cell = this.mapCells.get(key);

    if (occupied) {
      cell.hits++;
      this.mapDirty = true;
    } else {
      // Real walls get re-hit every scan so they survive
      // transient obstacles (foot, person) stop being hit and decay to 0

      // Echte Wände werden bei jedem Scan erneut getroffen, sodass sie überleben
      // vorübergehende Hindernisse (Fuß, Person) werden nicht mehr getroffen und verfallen zu 0
      
      if (cell.hits > 0) {
        cell.hits--;
        this.mapDirty = true;
      }
      cell.misses++;
      if (cell.misses === 1) {
        this.mapDirty = true;
      }
    }
  }

  // Rebuild the InstancedMesh matrices from mapCells data; throttled by mapUpdateIntervalMs for performance
  // InstancedMesh-Matrizen aus den mapCells-Daten neu aufbauen; durch mapUpdateIntervalMs gedrosselt für Performance
  updateMapVisuals() {
    const now = Date.now();
    if (!this.mapDirty) {
      return;
    }
    if (now - this.lastMapUpdate < this.settings.mapUpdateIntervalMs) {
      return;
    }

    const resolution = this.settings.mapResolution * this.settings.lidarScale;
    const wallH = this.settings.wallHeight;
    const threshold = this.settings.occupiedThreshold;
    const dummy = this._mapDummy;

    let freeIdx = 0;
    let occIdx = 0;

    // Plane geometry for free cells needs rotation to lie flat
    const freeRotMatrix = new THREE.Matrix4().makeRotationX(-Math.PI / 2);

    for (const [key, cell] of this.mapCells) {
      const [cx, cz] = key.split(',').map(Number);
      const wx = (cx + 0.5) * resolution;
      const wz = (cz + 0.5) * resolution;

      if (cell.hits >= threshold) {
        if (occIdx < this.maxMapInstances) {
          dummy.position.set(wx, wallH / 2, wz);
          dummy.updateMatrix();
          this.mapOccupiedInstances.setMatrixAt(occIdx, dummy.matrix);
          occIdx++;
        }
      } else if (cell.misses > 0) {
        if (freeIdx < this.maxMapInstances) {
          dummy.position.set(wx, 0.005, wz);
          dummy.rotation.set(-Math.PI / 2, 0, 0);
          dummy.updateMatrix();
          this.mapFreeInstances.setMatrixAt(freeIdx, dummy.matrix);
          dummy.rotation.set(0, 0, 0);
          freeIdx++;
        }
      }
    }

    this.mapFreeInstances.count = freeIdx;
    this.mapFreeInstances.instanceMatrix.needsUpdate = true;

    this.mapOccupiedInstances.count = occIdx;
    this.mapOccupiedInstances.instanceMatrix.needsUpdate = true;

    this.lastMapUpdate = now;
    this.mapDirty = false;
  }

  // Remove all map cells from memory, reset InstancedMesh counts, and delete persisted data from IndexedDB
  // Alle Kartenzellen aus dem Speicher entfernen, InstancedMesh-Zähler zurücksetzen und gespeicherte Daten aus IndexedDB löschen
  clearMap() {
    this.mapCells.clear();
    if (this.mapFreeInstances) {
      this.mapFreeInstances.count = 0;
      this.mapFreeInstances.instanceMatrix.needsUpdate = true;
    }
    if (this.mapOccupiedInstances) {
      this.mapOccupiedInstances.count = 0;
      this.mapOccupiedInstances.instanceMatrix.needsUpdate = true;
    }
    this.mapDirty = false;
    // clear from indexedDB aswell
    if (this._db) {
      try {
        const tx = this._db.transaction('state', 'readwrite');
        tx.objectStore('state').delete('mapCells');
      } catch (e) {}
    }
    console.log('Map cleared');
  }

  // Establish real-time connection to receive robot data via Server-Sent Events
  // Echtzeitverbindung herstellen, um Roboterdaten via Server-Sent Events zu empfangen
  connectToSSE() {
    if (this.isConnected) {
      console.log('Already connected to SSE');
      return;
    }

    const serverUrl = this.settings.serverUrl;

    try {
      this.updateServerStatus('connecting');
      this.eventSource = new EventSource(`${serverUrl}/events`);

      this.eventSource.onopen = () => {
        this.isConnected = true;
        this.reconnectAttempts = 0;

        this.updateServerStatus('connected');
        console.log('Connected to SSE');

        this.fetchServerStatus();
      };

      this.eventSource.onmessage = (event) => {
        try {
          const data = JSON.parse(event.data);
          this.handleSSEMessage(data);
        } catch (error) {
          console.error('Error processing SSE message:', error);
        }
      };

      this.eventSource.onerror = (event) => {
        console.error('SSE Verbindungsfehler:', event);
        this.handleSSEError();
      };
    } catch (error) {
      console.error('Error creating EventSource:', error);
      this.updateConnectionStatus('disconnected');
    }
  }

  fetchServerStatus() {
    console.log(
      `Fetching server status from: ${this.settings.serverUrl}/api/status`
    );
    fetch(`${this.settings.serverUrl}/api/status`)
      .then((response) => response.json())
      .then((data) => {
        console.log('Server status:', data);
        //document.getElementById('serverStatus').textContent = data.mqtt_status || 'Unbekannt';
      })
      .catch((error) => {
        console.error('Error fetching server status:', error);
        //document.getElementById('serverStatus').textContent = 'Fehler';
      });
  }

  addMeasurement(message) {
    const sourceAddr = this.standardizeMac(message.source);
    let hasChanged = false;

    if (!(sourceAddr in this.measurements)) {
      this.measurements[sourceAddr] = message.data;
      hasChanged = true;
    } else {
      message.data.forEach((msg) => {
        const measurementIndex = this.measurements[sourceAddr].findIndex(
          (m) => {
            const measurementTargetAddr = this.standardizeMac(m.target);
            const messageTargetAddr = this.standardizeMac(msg.target);
            return measurementTargetAddr === messageTargetAddr;
          }
        );

        if (measurementIndex !== -1) {
          if (this.measurements[sourceAddr][measurementIndex] !== msg) {
            this.measurements[sourceAddr][measurementIndex] = msg;
            hasChanged = true;
          }
        } else {
          this.measurements[sourceAddr].push(msg);
          hasChanged = true;
        }
      });
    }

    if (hasChanged) {
      this.calcStationPosition();
      console.log('Measurements', this.measurements);
    }
  }

  addStation(message) {
    const existingStation = this.stations.find(
      (s) => s.mac_address === message.mac_address
    );
    if (!existingStation) {
      this.stations.push(message);
      this.calcStationPosition();

      console.log(this.stations);
    }
  }

  calcStationPosition() {
    const allStations = [...this.stations];
    this.stationPositions = {};

    if (allStations.length === 0) {
      this.updateStationVisuals();
      return;
    }

    if (allStations.length === 1) {
      const stationAddr = this.standardizeMac(station[0].mac_address);
      this.stationPositions[stationAddr] = { x: 0, y: 0, z: 0 };
      this.updateStationVisuals();
      return;
    }

    const hasMeasurements = Object.keys(this.measurements).length > 0;
    if (!hasMeasurements) {
      allStations.forEach((station) => {
        const stationAddr = this.standardizeMac(station.mac_address);
        this.stationPositions[stationAddr] = { x: 0, y: 0, z: 0 };
      });
      this.updateStationVisuals();
      return;
    }

    this.positionStationsDynamically();
    this.updateStationVisuals();
  }

  positionStationsDynamically() {
    const positioned = new Set();
    const connectionGraph = this.buildConnectionGraph();

    console.log(
      'Verbindungsgraph erstellt:',
      connectionGraph.size,
      'Verbindungen'
    );

    const startStation = this.findBestStartStation(connectionGraph);
    const startAddr = this.standardizeMac(startStation.mac_address);
    this.stationPositions[startAddr] = { x: 0, y: 0, z: 0 };
    positioned.add(startAddr);

    console.log(`Startstation: ${startStation.mac_address} bei (0,0,0)`);

    while (positioned.size < this.stations.length) {
      const nextStation = this.findNextStationToPosition(
        positioned,
        connectionGraph
      );

      if (!nextStation) {
        this.stations.forEach((station) => {
          const addr = this.standardizeMac(station.mac_address);
          if (!positioned.has(addr)) {
            this.stationPositions[addr] = { x: 0, y: 0, z: 0 };
            positioned.add(addr);
            console.log(
              `Station ${station.mac_address} ohne Verbindung bei (0,0,0)`
            );
          }
        });
        break;
      }

      const newPosition = this.calculateOptimalPosition(
        nextStation,
        positioned,
        connectionGraph
      );
      const nextAddr = this.standardizeMac(nextStation.mac_address);
      this.stationPositions[nextAddr] = newPosition;
      positioned.add(nextAddr);

      console.log(
        `Station ${nextStation.mac_address} bei (${newPosition.x.toFixed(
          2
        )}, ${newPosition.y.toFixed(2)})`
      );
    }
  }

  buildConnectionGraph() {
    const graph = new Map();

    Object.keys(this.measurements).forEach((sourceAddr) => {
      this.measurements[sourceAddr].forEach((measurement) => {
        const targetAddr = this.standardizeMac(measurement.target);
        const distance = measurement.value;

        const key1 = `${sourceAddr}-${targetAddr}`;
        const key2 = `${targetAddr}-${sourceAddr}`;

        graph.set(key1, distance);
        graph.set(key2, distance);
      });
    });

    return graph;
  }

  findBestStartStation(connectionGraph) {
    const connectionCounts = new Map();

    this.stations.forEach((station) => {
      const addr = this.standardizeMac(station.mac_address);
      let count = 0;

      for (const key of connectionGraph.keys()) {
        if (key.startsWith(addr + '-')) {
          count++;
        }
      }

      connectionCounts.set(station, count);
    });

    let bestStation = this.stations[0];
    let maxConnections = 0;

    for (const [station, count] of connectionCounts) {
      if (count > maxConnections) {
        maxConnections = count;
        bestStation = station;
      }
    }

    console.log(
      `Beste Startstation: ${bestStation.mac_address} mit ${maxConnections} Verbindungen`
    );
    return bestStation;
  }

  findNextStationToPosition(positioned, connectionGraph) {
    for (const station of this.stations) {
      const addr = this.standardizeMac(station.mac_address);
      if (positioned.has(addr)) continue;

      for (const positionedAddr of positioned) {
        const key = `${positionedAddr}-${addr}`;
        if (connectionGraph.has(key)) {
          return station;
        }
      }
    }

    return null;
  }

  calculateOptimalPosition(station, positioned, connectionGraph) {
    const stationAddr = this.standardizeMac(station.mac_address);
    const constraints = [];

    for (const positionedAddr of positioned) {
      const key = `${positionedAddr}-${stationAddr}`;
      if (connectionGraph.has(key)) {
        const distance = connectionGraph.get(key);
        const position = this.stationPositions[positionedAddr];

        constraints.push({
          position: position,
          distance: distance,
          addr: positionedAddr,
        });
      }
    }

    console.log(
      `Positioniere ${station.mac_address} mit ${constraints.length} Constraints, Distribution: ${this.spatialDistribution}`
    );

    if (constraints.length === 0) {
      return this.calculateFallbackPosition(positioned.size);
    }

    if (constraints.length === 1) {
      return this.calculateSingleConstraintPosition(
        constraints[0],
        positioned.size
      );
    }

    if (constraints.length >= 2) {
      return this.calculateMultiConstraintPosition(
        constraints,
        positioned.size
      );
    }
  }

  calculateMultiConstraintPosition(constraints, stationIndex) {
    const trilaterationResult = this.trilateratePosition(constraints);

    if (trilaterationResult && this.spatialDistribution < 0.3) {
      return trilaterationResult;
    }

    return this.calculateDistributedPosition(
      constraints,
      trilaterationResult,
      stationIndex
    );
  }

  calculateDistributedPosition(constraints, exactPosition, stationIndex) {
    if (!exactPosition) {
      return this.calculateApproximatePosition(constraints, stationIndex);
    }

    const spreadFactor = this.spatialDistribution;
    const centroid = this.calculateCentroid(constraints);
    const directionVector = {
      x: exactPosition.x - centroid.x,
      y: exactPosition.y - centroid.y,
    };

    const enhancedPosition = {
      x: centroid.x + directionVector.x * (1 + spreadFactor),
      y: centroid.y + directionVector.y * (1 + spreadFactor),
      z: 0,
    };

    return this.clampToBounds(enhancedPosition);
  }

  calculateApproximatePosition(constraints, stationIndex) {
    const centroid = this.calculateCentroid(constraints);
    const avgDistance =
      constraints.reduce((sum, c) => sum + c.distance, 0) / constraints.length;

    const baseAngle =
      stationIndex * ((2 * Math.PI) / Math.max(4, this.stations.length));
    const spreadAngle = this.spatialDistribution * Math.PI;
    const finalAngle = baseAngle + (Math.random() - 0.5) * spreadAngle;

    const radius = avgDistance * (0.8 + this.spatialDistribution * 0.4);

    return this.clampToBounds({
      x: centroid.x + radius * Math.cos(finalAngle),
      y: centroid.y + radius * Math.sin(finalAngle),
      z: 0,
    });
  }

  calculateCentroid(constraints) {
    const sum = constraints.reduce(
      (acc, c) => ({
        x: acc.x + c.position.x,
        y: acc.y + c.position.y,
      }),
      { x: 0, y: 0 }
    );

    return {
      x: sum.x / constraints.length,
      y: sum.y / constraints.length,
    };
  }

  clampToBounds(position) {
    return {
      x: Math.max(
        this.distributionBounds.minX,
        Math.min(this.distributionBounds.maxX, position.x)
      ),
      y: Math.max(
        this.distributionBounds.minY,
        Math.min(this.distributionBounds.maxY, position.y)
      ),
      z: Math.max(
        this.distributionBounds.minZ,
        Math.min(this.distributionBounds.maxZ, position.z)
      ),
    };
  }

  setSpatialDistribution(value) {
    this.spatialDistribution = Math.max(0.0, Math.min(1.0, value));
    console.log(`Räumliche Verteilung auf ${this.spatialDistribution} gesetzt`);
    console.log(
      `${
        this.spatialDistribution * 100
      }% Flächigkeit (0% = linear, 100% = maximal verteilt)`
    );

    this.calcStationPosition();
  }

  setDistributionBounds(minX, maxX, minY, maxY, minZ = 0, maxZ = 0) {
    this.distributionBounds = { minX, maxX, minY, maxY, minZ, maxZ };
    console.log(`Verteilungsbereich gesetzt:`, this.distributionBounds);

    this.calcStationPosition();
  }

  calculateSingleConstraintPosition(constraint, stationIndex) {
    const baseAngle = stationIndex * (Math.PI / 4);

    if (this.spatialDistribution < 0.1) {
      return {
        x: constraint.position.x + constraint.distance,
        y: constraint.position.y,
        z: 0,
      };
    } else {
      const spreadAngle = this.spatialDistribution * Math.PI;
      const actualAngle = baseAngle * spreadAngle;

      return {
        x: constraint.position.x + constraint.distance * Math.cos(actualAngle),
        y: constraint.position.y + constraint.distance * Math.sin(actualAngle),
        z: 0,
      };
    }
  }

  calculateFallbackPosition(stationIndex) {
    if (this.spatialDistribution < 0.1) {
      return {
        x: stationIndex * 5,
        y: 0,
        z: 0,
      };
    } else {
      const angle =
        (stationIndex * 2 * Math.PI) / Math.max(4, this.stations.length);
      const radius = this.spatialDistribution * 10;

      return {
        x: radius * Math.cos(angle),
        y: radius * Math.sin(angle),
        z: 0,
      };
    }
  }

  trilateratePosition(constraints) {
    const [c1, c2] = constraints;

    const x1 = c1.position.x,
      y1 = c1.position.y,
      r1 = c1.distance;
    const x2 = c2.position.x,
      y2 = c2.position.y,
      r2 = c2.distance;

    const d = Math.sqrt(Math.pow(x2 - x1, 2) + Math.pow(y2 - y1, 2));

    if (d === 0 || d > r1 + r2 || d < Math.abs(r1 - r2)) {
      console.warn('Trilateration nicht möglich, verwende Schätzung');
      return {
        x: c1.position.x + r1,
        y: c1.position.y,
        z: 0,
      };
    }

    const a = (r1 * r1 - r2 * r2 + d * d) / (2 * d);
    const h = Math.sqrt(r1 * r1 - a * a);

    const cx = x1 + (a * (x2 - x1)) / d;
    const cy = y1 + (a * (y2 - y1)) / d;

    const x = cx + (h * (y2 - y1)) / d;
    const y = cy - (h * (x2 - x1)) / d;

    if (constraints.length >= 3) {
      const c3 = constraints[2];
      const actualDist = Math.sqrt(
        Math.pow(x - c3.position.x, 2) + Math.pow(y - c3.position.y, 2)
      );
      const expectedDist = c3.distance;

      if (Math.abs(actualDist - expectedDist) > 0.5) {
        console.log(
          `Trilateration Abweichung: ${Math.abs(
            actualDist - expectedDist
          ).toFixed(2)}m`
        );
      }
    }

    return { x: x, y: y, z: 0 };
  }

  analyzeMeasurementConnections() {
    const connections = new Map();
    const stationAddrs = this.stations.map((s) =>
      this.standardizeMac(s.mac_address)
    );

    Object.keys(this.measurements).forEach((sourceAddr) => {
      this.measurements[sourceAddr].forEach((measurement) => {
        const targetAddr = this.standardizeMac(measurement.target);
        const distance = measurement.value;

        const key1 = `${sourceAddr}-${targetAddr}`;
        const key2 = `${targetAddr}-${sourceAddr}`;

        connections.set(key1, distance);
        connections.set(key2, distance);

        console.log(
          `Connection: ${sourceAddr} <-> ${targetAddr} = ${distance} `
        );
      });
    });

    const anchors = this.stations
      .filter((s) => s.type === 'ANCHOR')
      .slice(0, 3);
    let triangleConnections = 0;

    if (anchors.length >= 3) {
      for (let i = 0; i < 3; i++) {
        for (let j = i + 1; j < 3; j++) {
          const anchorA = this.standardizeMac(anchors[i]);
          const anchorB = this.standardizeMac(anchors[j]);
          const key = `${anchorA}-${anchorB}`;
          if (connections.has(key)) {
            triangleConnections++;
            console.log(`Verbindung ${i + 1}-${j + 1} vorhanden`);
          } else {
            console.log(`Verbindung ${i + 1}-${j + 1} fehlt`);
          }
        }
      }
    }

    const canTrilaterate = triangleConnections >= 2;
    const canChainPosition = connections.size > 0;

    console.log(`Trilateration: ${canTrilaterate} (${triangleConnections}/3)`);
    console.log(`Chain: ${canChainPosition}`);

    return {
      connections,
      canTrilaterate,
      canChainPosition,
      triangleConnections,
    };
  }

  standardizeMac(mac) {
    if (!mac) return '';
    return mac.toString().replaceAll(':', '').replaceAll('-', '').toLowerCase();
  }

  positionByChain(analysis) {
    const { connections } = analysis;
    const positioned = new Set();

    const firstStation = this.stations[0];
    const firstStationAddr = this.standardizeMac(firstStation);
    this.stationPositions[firstStationAddr] = { x: 0, y: 0, z: 0 };
    positioned.add(firstStationAddr);

    let angle = 0;
    const angleIncrement = Math.PI / 3;

    while (positioned.size < this.stations.length) {
      let foundNew = false;

      this.stations.forEach((station) => {
        const stationAddr = this.standardizeMac(station.mac_address);
        if (positioned.has(stationAddr)) return;

        for (const positionedAddr of positioned) {
          const key1 = `${positionedAddr}-${stationAddr}`;
          const key2 = `${stationAddr}-${positionedAddr}`;

          if (connections.has(key1) || connections.has(key2)) {
            const distance = connections.get(key1) || connections.get(key2);
            const basePos = this.stationPositions[positionedAddr];

            const newPosition = {
              x: basePos.x + distance * Math.cos(angle),
              y: basePos.y + distance * Math.sin(angle),
              z: 0,
            };

            this.stationPositions[stationAddr] = newPosition;
            positioned.add(stationAddr);

            angle += angleIncrement;
            foundNew = true;
            break;
          }
        }
      });

      if (!foundNew) {
        this.stations.forEach((station, i) => {
          const stationAddr = this.standardizeMac(station.mac_address);
          if (!positioned.has(stationAddr)) {
            const hash = this.generateDeterministicHash(station.mac_address);
            const fallbackAngle = (i * Math.PI) / 2 + (hash % 100) / 100;
            const fallbackRadius = 3 + (hash % 50) / 25;

            this.stationPositions[stationAddr] = {
              x: fallbackRadius * Math.cos(fallbackAngle),
              y: fallbackRadius * Math.sin(fallbackAngle),
              z: 0,
            };

            positioned.add(stationAddr);
          }
        });
        break;
      }
    }
  }

  generateDeterministicHash(macAddress) {
    let hash = 0;
    const str = macAddress.toString();

    for (let i = 0; i < str.length; i++) {
      const char = str.charCodeAt(i);
      hash = (hash << 5) - hash + char;
      hash = hash & hash;
    }

    return Math.abs(hash);
  }

  arrangeStationsWithDistances() {
    this.stations.forEach((station, i) => {
      const stationAddr = this.standardizeMac(station.mac_address);
      if (i === 0) {
        this.stationPositions[stationAddr] = { x: 0, y: 0, z: 0 };
      } else {
        const distance = this.getDistanceBetweenStations(
          this.stations[0],
          station
        );

        if (distance !== null) {
          const angle = i * ((2 * Math.PI) / this.stations.length);
          this.stationPositions[stationAddr] = {
            x: distance * Math.cos(angle),
            y: distance * Math.sin(angle),
            z: 0,
          };
        } else {
          const angle = i * ((2 * Math.PI) / this.stations.length);
          const radius = 5;
          this.stationPositions[stationAddr] = {
            x: radius * Math.cos(angle),
            y: radius * Math.sin(angle),
            z: 0,
          };
        }
      }
    });
  }

  addDistanceLabel(posA, posB, distance) {}

  addStationLabel(stationGroup, station, position) {}

  createMeasurementLine(pos1, pos2, distance, sourceMac, targetMac) {
    const actualDistance = Math.sqrt(
      Math.pow(pos2.x - pos1.x, 2) +
        Math.pow(pos2.y - pos1.y, 2) +
        Math.pow(pos2.z - pos1.z, 2)
    );

    console.log(`Linie: ${sourceMac} -> ${targetMac}`);
    console.log(`  Gemessene Distanz: ${distance}m`);
    console.log(`  Reale Position-Distanz: ${actualDistance.toFixed(2)}m`);
    console.log(
      `  Abweichung: ${Math.abs(actualDistance - distance).toFixed(2)}m`
    );

    const points = [
      new THREE.Vector3(pos1.x, pos1.z, pos1.y),
      new THREE.Vector3(pos2.x, pos2.z, pos2.y),
    ];

    const geometry = new THREE.BufferGeometry().setFromPoints(points);

    const normalizedDistance = Math.min(distance / 25, 1);
    const color = new THREE.Color().setHSL(
      0.3 - normalizedDistance * 0.3,
      0.8,
      0.5
    );

    const material = new THREE.LineBasicMaterial({
      color: color,
      transparent: true,
      opacity: 0.8,
      linewidth: 2,
    });

    const line = new THREE.Line(geometry, material);
    line.userData = {
      isMeasurementLine: true,
      distance: distance,
      actualDistance: actualDistance,
      sourceMac: sourceMac,
      targetMac: targetMac,
    };

    this.uwbGroup.add(line);

    this.addDistanceLabelToLine(pos1, pos2, distance);
  }

  addDistanceLabelToLine(pos1, pos2, distance) {
    const midpoint = {
      x: (pos1.x + pos2.x) / 2,
      y: (pos1.y + pos2.y) / 2,
      z: (pos1.z + pos2.z) / 2 + 0.5,
    };

    const canvas = document.createElement('canvas');
    const context = canvas.getContext('2d');
    canvas.width = 120;
    canvas.height = 32;

    context.fillStyle = 'rgba(0, 0, 0, 0.8)';
    context.fillRect(0, 0, canvas.width, canvas.height);

    context.fillStyle = '#ffffff';
    context.font = 'bold 14px Arial';
    context.textAlign = 'center';
    context.fillText(`${distance}m`, canvas.width / 2, 20);

    const texture = new THREE.CanvasTexture(canvas);
    const labelMaterial = new THREE.MeshBasicMaterial({
      map: texture,
      transparent: true,
    });

    const labelGeometry = new THREE.PlaneGeometry(1.5, 0.4);
    const label = new THREE.Mesh(labelGeometry, labelMaterial);
    label.position.set(midpoint.x, midpoint.z, midpoint.y);
    label.userData = { isMeasurementLine: true };

    this.uwbGroup.add(label);
  }

  drawMeasurementLines() {
    this.uwbGroup.children = this.uwbGroup.children.filter(
      (child) => !child.userData.isMeasurementLine
    );

    console.log(
      'Zeichne Measurement-Linien für',
      Object.keys(this.measurements).length,
      'Quellen'
    );

    Object.keys(this.measurements).forEach((sourceAddr) => {
      const sourceStation = this.stations.find(
        (s) => this.standardizeMac(s.mac_address) === sourceAddr
      );

      if (!sourceStation) {
        console.warn(`Source Station nicht gefunden für: ${sourceAddr}`);
        return;
      }

      const sourcePos = this.stationPositions[sourceAddr];
      if (!sourcePos) {
        console.warn(
          `Source Position nicht gefunden für: ${sourceStation.mac_address}`
        );
        return;
      }

      this.measurements[sourceAddr].forEach((measurement) => {
        const targetAddr = this.standardizeMac(measurement.target);

        const targetStation = this.stations.find(
          (s) => this.standardizeMac(s.mac_address) === targetAddr
        );

        if (!targetStation) {
          console.warn(
            `Target Station nicht gefunden für: ${measurement.target}`
          );
          return;
        }

        const targetPos = this.stationPositions[targetAddr];
        if (!targetPos) {
          console.warn(
            `Target Position nicht gefunden für: ${targetStation.mac_address}`
          );
          return;
        }

        const connectionId = this.getConnectionId(sourceAddr, targetAddr);
        if (this.drawnConnections && this.drawnConnections.has(connectionId)) {
          console.log(`Verbindung bereits gezeichnet: ${connectionId}`);
          return;
        }

        console.log(
          `Zeichne Messung: ${sourceStation.mac_address} -> ${targetStation.mac_address} = ${measurement.value}m`
        );
        this.createMeasurementLine(
          sourcePos,
          targetPos,
          measurement.value,
          sourceStation.mac_address,
          targetStation.mac_address
        );

        if (!this.drawnConnections) {
          this.drawnConnections = new Set();
        }
        this.drawnConnections.add(connectionId);
      });
    });

    this.drawnConnections = new Set();
  }

  getConnectionId(addr1, addr2) {
    const sorted = [addr1, addr2].sort();
    return `${sorted[0]}<->${sorted[1]}`;
  }

  renderStationAtPosition(station, position) {
    const stationGroup = new THREE.Group();
    stationGroup.userData = {
      mac_address: station.mac_address,
      type: station.type,
      id: station.id,
      isStation: true,
    };

    const color = station.type === 'ANCHOR' ? '#00ff00' : '#ff6600';
    const emissiveColor = station.type === 'ANCHOR' ? '#004400' : '#440000';

    const markerGeometry =
      station.type === 'ANCHOR'
        ? new THREE.CylinderGeometry(0.3, 0.3, 1, 8)
        : new THREE.SphereGeometry(0.4, 8, 6);

    const markerMaterial = new THREE.MeshLambertMaterial({
      color: color,
      emissive: emissiveColor,
      emissiveIntensity: 0.3,
    });

    const marker = new THREE.Mesh(markerGeometry, markerMaterial);
    marker.position.set(position.x, position.z, position.y);
    stationGroup.add(marker);

    //this.addStationLabel(stationGroup, station, position);

    this.uwbGroup.add(stationGroup);
  }

  arrangeStationsInCircle() {
    const radius = 5;
    const angleStep = (2 * Math.PI) / this.stations.length;

    this.stations.forEach((station, index) => {
      const angle = index * angleStep;
      this.stationPositions[station.mac_address] = {
        x: radius * Math.cos(angle),
        y: radius * Math.sin(angle),
        z: 0,
      };
    });

    console.log('Stationen im Kreis angeordnet');
  }

  updateStationVisuals() {
    const toRemove = [];
    this.uwbGroup.children.forEach((child) => {
      if (child.userData.isStation || child.userData.isMeasurementLine) {
        toRemove.push(child);
      }
    });

    toRemove.forEach((child) => {
      this.uwbGroup.remove(child);
      if (child.geometry) child.geometry.dispose();
      if (child.material) {
        if (Array.isArray(child.material)) {
          child.material.forEach((mat) => mat.dispose());
        } else {
          child.material.dispose();
        }
      }
    });

    this.stations.forEach((station) => {
      const stationAddr = this.standardizeMac(station.mac_address);
      const position = this.stationPositions[stationAddr];
      if (!position) return;

      this.renderStationAtPosition(station, position);
    });

    this.drawMeasurementLines();
  }

  calcPositionByTrilateration(station, refAnchors) {
    const distances = [];

    refAnchors.forEach((anchor) => {
      const anchorAddr = this.standardizeMac(anchor.mac_address);
      const distance = this.getDistanceBetweenStations(
        station.mac_address,
        anchor.mac_address
      );

      if (distance !== null) {
        distances.push({
          anchor: anchor.mac_address,
          distance: distance,
          position: this.stationPositions[anchorAddr],
        });
      }
    });

    if (distances.length < 3) {
      console.warn(
        `Nicht genügend Distanzmessungen für ${station.mac_address}: ${distances.length}/3`
      );
      return null;
    }

    const [pA, pB, pC] = distances;
    const [x1, y1] = [pA.position.x, pA.position.y];
    const [x2, y2] = [pB.position.x, pB.position.y];
    const [x3, y3] = [pC.position.x, pC.position.y];
    const [r1, r2, r3] = [pA.distance, pB.distance, pC.distance];

    const A = 2 * x2 - 2 * x1;
    const B = 2 * y2 - 2 * y1;
    const C =
      Math.pow(r1, 2) -
      Math.pow(r2, 2) -
      Math.pow(x1, 2) +
      Math.pow(x2, 2) -
      Math.pow(y1, 2) +
      Math.pow(y2, 2);
    const D = 2 * x3 - 2 * x2;
    const E = 2 * y3 - 2 * y2;
    const F =
      Math.pow(r2, 2) -
      Math.pow(r3, 2) -
      Math.pow(x2, 2) +
      Math.pow(x3, 2) -
      Math.pow(y2, 2) +
      Math.pow(y3, 2);

    const denominator = E * A - B * D;

    if (Math.abs(denominator) < 0.0001) {
      console.warn('Trilateration: Div durch Null');
      return null;
    }

    const x = (C * E - F * B) / denominator;
    const y = (A * F - D * C) / denominator;

    return { x: x, y: y, z: 0 };
  }

  trilaterateStations() {
    const anchors = this.stations.filter((s) => s.type === 'ANCHOR');

    const anchor1Addr = this.standardizeMac(anchors[0].mac_address);
    const anchor2Addr = this.standardizeMac(anchors[1].mac_address);
    const anchor3Addr = this.standardizeMac(anchors[2].mac_address);

    this.stationPositions[anchor1Addr] = { x: 0, y: 0, z: 0 };
    this.stationPositions[anchor2Addr] = { x: 10, y: 0, z: 0 };
    this.stationPositions[anchor3Addr] = { x: 5, y: 8, z: 0 };

    console.log('Referenz-Anchors gesetzt');
    const remainingStations = this.stations.filter((s, index) => index >= 3);

    remainingStations.forEach((station) => {
      const position = this.calcPositionByTrilateration(
        station,
        anchors.slice(0, 3)
      );

      if (position) {
        this.stationPositions[station.mac_address] = position;
        console.log(`Station ${station.mac_address} positioniert:`, position);
      } else {
        const hash = this.generateDeterministicHash(station.mac_address);

        this.stationPositions[stationAddr] = {
          x: (hash % 100) / 10 - 5,
          y: ((hash >> 8) % 100) / 10 - 5,
          z: 0,
        };
        console.warn(`Fallback Position für Station ${station.mac_address}`);
      }
    });
  }

  getDistanceBetweenStations(macA, macB) {
    const addrA = this.standardizeMac(macA);
    const addrB = this.standardizeMac(macB);

    if (this.measurements[addrA]) {
      const measurement = this.measurements[addrA].find(
        (m) => this.standardizeMac(m.target) === addrB
      );
      if (measurement) return measurement.value;
    }

    if (this.measurements[addrB]) {
      const measurement = this.measurements[addrB].find(
        (m) => this.standardizeMac(m.target) === addrA
      );
      if (measurement) return measurement.value;
    }

    return null;
  }

  renderStation(station) {
    const stationGroup = new THREE.Group();
    stationGroup.userDate = {
      mac_address: station.mac_address,
      type: station.type,
      id: station.id,
    };

    const markerGeometry = new THREE.CylinderGeometry(0.3, 0.3, 1, 8);
    const markerMaterial = new THREE.MeshLambertMaterial({
      color: '#ff0000',
      emissive: '#ff0000',
      emissiveIntensity: 0.2,
    });
    const marker = new THREE.Mesh(markerGeometry, markerMaterial);
    marker.position.set(0, 0, 0);
    stationGroup.add(marker);

    this.uwbGroup.add(stationGroup);
  }

  updateServerStatus(status) {
    const statusIndicator = document.querySelector('.status-indicator');
    const statusText = document.getElementById('server-status');

    statusIndicator.className = `status-indicator status-${status}`;

    switch (status) {
      case 'connected':
        statusText.textContent = 'Verbunden';
        break;
      case 'disconnected':
        statusText.textContent = 'Getrennt';
        break;
      case 'connecting':
        statusText.textContent = 'Verbinden...';
        break;
      case 'error':
        statusText.textContent = 'Fehler';
        break;
      default:
        statusText.textContent = 'Unbekannt';
    }
  }

  disconnectFromSSE() {
    if (this.eventSource) {
      this.eventSource.close();
      this.eventSource = null;
      this.isConnected = false;
      console.log('Disconnected from SSE');
    }
  }

  onWindowResize() {
    this.camera.aspect = window.innerWidth / window.innerHeight;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(window.innerWidth, window.innerHeight);
  }

  debugSpatialDistribution() {
    console.log('=== SPATIAL DISTRIBUTION DEBUG ===');
    console.log(
      `Distribution Level: ${this.spatialDistribution} (${
        this.spatialDistribution * 100
      }%)`
    );
    console.log(`Bounds:`, this.distributionBounds);

    if (Object.keys(this.stationPositions).length > 1) {
      const positions = Object.values(this.stationPositions);
      const distances = [];

      for (let i = 0; i < positions.length; i++) {
        for (let j = i + 1; j < positions.length; j++) {
          const dist = Math.sqrt(
            Math.pow(positions[i].x - positions[j].x, 2) +
              Math.pow(positions[i].y - positions[j].y, 2)
          );
          distances.push(dist);
        }
      }

      const avgDistance =
        distances.reduce((sum, d) => sum + d, 0) / distances.length;
      const maxDistance = Math.max(...distances);
      const minDistance = Math.min(...distances);

      console.log(`Durchschnittliche Distanz: ${avgDistance.toFixed(2)}m`);
      console.log(
        `Min/Max Distanz: ${minDistance.toFixed(2)}m / ${maxDistance.toFixed(
          2
        )}m`
      );
      console.log(
        `Verteilungsvariation: ${(
          ((maxDistance - minDistance) / avgDistance) *
          100
        ).toFixed(1)}%`
      );
    }

    console.log('===================================');
  }
}

window.addEventListener('load', () => {
  const canvas = new Canvas();
});
