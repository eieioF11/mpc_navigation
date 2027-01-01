(() => {
  "use strict";

  // =========================================================================
  // 1. Top Bar Tabs & Client Buttons Configuration
  // =========================================================================
  const VIEW_TABS = [
    { id: "nav3d",  label: "3D Nav",  pane: "pane-3d",     layout: "global" },
    { id: "grid",   label: "2D Grid", pane: "pane-grid",   layout: null     },
    { id: "logs",   label: "Logs",    pane: "pane-logs",   layout: null     },
    { id: "manage", label: "Manage",  pane: "pane-manage", layout: null     },
  ];

  const CLIENT_TOP_BUTTONS = [
    {
      id: "btn-follow",
      label: () => {
        const names = { off: "Follow: Off", lookat: "Follow: Orbit", topdown: "Follow: Top" };
        return names[state.followMode] || "Follow";
      },
      isActive: () => state.followMode !== "off",
      onClick: () => {
        const order = ["off", "lookat", "topdown"];
        const next = order[(order.indexOf(state.followMode) + 1) % order.length];
        setFollowMode(next);
      },
    },
    {
      id: "btn-reset-cam",
      label: () => "Reset View",
      onClick: () => {
        scene3d.resetCamera(state.robotPos);
        grid2d.fitToView();
      },
    },
    {
      id: "btn-clear-viewer",
      label: () => "Clear",
      onClick: () => {
        clearViewerDisplay();
        sendServerAction("viewer_reset", {});
      },
    },
    {
      id: "btn-horizon",
      label: () => "Horizon",
      isActive: () => state.showHorizon,
      onClick: () => setHorizonVisible(!state.showHorizon),
    },
    {
      id: "btn-controls",
      label: () => "Controls",
      isActive: () => !document.getElementById("controls-panel").classList.contains("hidden"),
      onClick: () => {
        document.getElementById("controls-panel").classList.toggle("hidden");
        refreshClientButtons();
        syncAltitudeDockVisibility();
      },
    },
    {
      id: "btn-drawer",
      label: () => "Log Drawer",
      isActive: () => document.getElementById("log-drawer").classList.contains("open"),
      onClick: () => {
        document.getElementById("log-drawer").classList.toggle("open");
        refreshClientButtons();
        resizeAllCanvases();
      },
    },
  ];

  // =========================================================================
  // 2. Shared Application State
  // =========================================================================
  const BIN_TYPE = {
    POINT_CLOUD:  0x01,
    GLOBAL_PATH:  0x02,
    OPTI_PATH:    0x03,
    GRID_MAP:     0x04,
    MPPI_SAMPLES: 0x05,
    TERRAIN_MAP:  0x06,
  };

  const state = {
    activeTab: "nav3d",
    followMode: "lookat", // "off" | "lookat" | "topdown"
    cameraMode: "orbit",  // "orbit" | "topdown"
    terrainColorMode: "cost_elev", // "cost_elev" | "elevation" | "cost"
    terrainAlpha: 0.85,
    sampleAlpha: 0.75,
    pointSize: 2.5,
    zMin: -0.5,
    zMax: 3.0,
    goalMode: false,
    goalPreview: null, // { x, y, z, yaw } while dragging
    aerialMode: false,
    goalZMode: "terrain", // "terrain" | "agl" | "abs"
    goalZModeUserSet: false,
    goalZ: 1.2, // [m] target altitude (Abs Z) or offset above terrain (AGL)
    showHorizon: true,
    horizon: {
      enabled: false,
      holonomic: false,
      dt: 0.1,
      vx: [],
      vy: [],
      w: [],
    },
    layers: {
      terrain: true,
      samples: true,
      opti: true,
      globalPath: true,
      goals: true,
      footprint: true,
      cloud: true,
      grid2d: false,
      floor: true,
      axes: true,
    },
    footprint: {
      enable: true,
      shape: "polygon", // "polygon" | "circle"
      radius: 0.45,
      points: [[0.45, 0.38], [0.45, -0.38], [-0.45, -0.38], [-0.45, 0.38]],
    },
    hasPose: false,
    poseReady: false,
    poseReason: "no_localization_source",
    mapPose: identityMat4(),
    robotPos: [0, 0, 0],
    robotYaw: 0,
    tfSource: "waiting...",
    nav: {
      status: "standby",
      planner: "ilqr",
      solve_time_ms: 0,
      vx: 0,
      vy: 0,
      w: 0,
      goal: null,
      sub_goal: null,
    },
    twist: {
      source: "/auto/cmd_vel",
      mode: "auto",
      auto_topic: "/auto/cmd_vel",
      manual_topic: "/manual/cmd_vel",
      ems: false,
      ems_available: false,
      auto_cmd_active: false,
      auto_cmd: { vx: 0, vy: 0, vz: 0, w: 0 },
      manual_cmd_active: false,
      manual_cmd: { vx: 0, vy: 0, vz: 0, w: 0 },
      holonomic: false,
      max_vx: 0.6,
      max_vy: 0.4,
      max_vz: 0.6,
      max_w: 1.2,
    },
    joystick: {
      open: false,
      driveMode: "turn", // "turn" (vx/w) | "strafe" (vx/vy)
      linScale: 1.0,
      angScale: 1.0,
      stickX: 0,
      stickY: 0,
      btnYaw: 0,
      btnVz: 0,
      keys: new Set(),
      pointerId: null,
      timer: null,
      active: false,
      customPos: null, // { left, top } once dragged by user
    },
    counts: { cloud: 0, global_path: 0, opti_path: 0, samples: 0 },
    clients: 1,
    globalPathData: null,
    optiPathData: null,
    sampleVerts: null, // Float32Array (stride 7: x,y,z,r,g,b,a)
    terrain: null,     // { width, height, resolution, originX, originY, baseZ, elev, cost }
    hasOccupancyGrid: false,
    gridMeta: null,
    logs: [],
    logFilterLevel: "ALL",
    logSearch: "",
    serverActions: [],
    system: {
      launchFiles: [],
      launchSig: null,
      launchDirInitialized: false,
      showLaunchToast: false,
      nav: { running: false, launch_file: "", uptime_sec: 0 },
      rosbag: { recording: false, default_dir: "~/rosbag", dir: "~/rosbag", output_path: "", duration_sec: 0, topic_count: 0 },
      topics: [],
      topicSig: null,
      selectedTopics: new Set(),
      knownTopics: new Set(),
      topicSearch: "",
      dirInitialized: false,
      metrics: null,
      cpuHistory: [],
      memHistory: [],
      bagMgr: {
        dir: "~/rosbag",
        resolvedDir: "",
        exists: true,
        bags: [],
        totalBytes: 0,
        diskFreeGb: 0,
        diskTotalGb: 0,
        selected: new Set(),
        search: "",
        pendingDeleteNames: [],
      },
      manageSubtab: "bags",
      plugins: {
        person_follower: {
          available: false,
          enabled: false,
          status: "stopped",
          backend: "",
          locked_id: -1,
          track_count: 0,
          target_dist_m: 0.0,
          has_target: false,
          has_frame: false,
          frame_seq: 0,
        },
        explorer: {
          available: false,
          state: "idle",
        },
        visible: {
          person_follower: localStorage.getItem("mpc_nav_plugin_vis_person_follower") !== "false",
          explorer: localStorage.getItem("mpc_nav_plugin_vis_explorer") !== "false",
          slam_explorer: localStorage.getItem("mpc_nav_plugin_vis_slam_explorer") !== "false",
        },
        list: [],
        configPath: "",
        configRaw: "",
        configParsed: null,
        pfLarge: localStorage.getItem("mpc_nav_plugin_pf_large") === "true",
      },
      dataLogMgr: {
        dirInitialized: false,
        dir: "",
        defaultDir: "",
        resolvedDir: "",
        exists: true,
        loggingActive: false,
        loggerRunning: false,
        sessions: [],
        totalBytes: 0,
        totalCsvs: 0,
        emptyCount: 0,
        diskFreeGb: 0,
        diskTotalGb: 0,
        selected: new Set(),
        expanded: new Set(),
        search: "",
        hideEmpty: false,
        pendingDelete: null,
        activeSession: "",
        activeFile: "",
        viewMode: "plot", // "plot" | "table" | "both"
        loading: false,
        csv: null,
        byteOffset: 0,
        liveMode: false,
        liveWaiting: false,
        liveWindowSec: 30,
        liveTimer: null,
        liveInFlight: false,
        liveLastTickMs: 0,
        liveRowsPerSec: 0,
        listPollTimer: null,
        rosStreams: new Map(), // file -> { headers, csv, lastRxMs, totalRows }
        xCol: 0,
        selectedCols: new Set(),
        zoomRange: null,
        dragZoom: null,
        hoverIdx: -1,
        tablePage: 0,
        tablePageSize: 200,
      },
      cfgMgr: {
        dirInitialized: false,
        files: [],
        activeFile: "",
        fullPath: "",
        params: [],
        draftValues: new Map(),
        rawOriginal: "",
        rawDraft: "",
        mode: "form",
        search: "",
        showListToast: false,
      },
      viewers: {
        rosPeers: new Map(),
        probeState: new Map(),
        probeSeq: 0,
      },
    },
  };

  // =========================================================================
  // 3. Column-Major Mat4 Math Helpers (Z-Up ROS Coordinate System)
  // =========================================================================
  function identityMat4() {
    return new Float32Array([
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1,
    ]);
  }

  function mat4Multiply(a, b) {
    const out = new Float32Array(16);
    for (let c = 0; c < 4; c++) {
      const b0 = b[c * 4 + 0];
      const b1 = b[c * 4 + 1];
      const b2 = b[c * 4 + 2];
      const b3 = b[c * 4 + 3];
      out[c * 4 + 0] = a[0] * b0 + a[4] * b1 + a[8]  * b2 + a[12] * b3;
      out[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9]  * b2 + a[13] * b3;
      out[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
      out[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
    }
    return out;
  }

  function mat4Perspective(fovRad, aspect, near, far) {
    const f = 1.0 / Math.tan(fovRad / 2);
    const nf = 1.0 / (near - far);
    const out = new Float32Array(16);
    out[0] = f / aspect;
    out[5] = f;
    out[10] = (far + near) * nf;
    out[11] = -1;
    out[14] = 2 * far * near * nf;
    return out;
  }

  function mat4LookAt(eye, target, up) {
    let zx = eye[0] - target[0];
    let zy = eye[1] - target[1];
    let zz = eye[2] - target[2];
    let len = Math.hypot(zx, zy, zz) || 1;
    zx /= len; zy /= len; zz /= len;

    let xx = up[1] * zz - up[2] * zy;
    let xy = up[2] * zx - up[0] * zz;
    let xz = up[0] * zy - up[1] * zx;
    len = Math.hypot(xx, xy, xz);
    if (len < 1e-6) {
      xx = 1; xy = 0; xz = 0;
    } else {
      xx /= len; xy /= len; xz /= len;
    }

    const yx = zy * xz - zz * xy;
    const yy = zz * xx - zx * xz;
    const yz = zx * xy - zy * xx;

    const out = new Float32Array(16);
    out[0] = xx; out[4] = xy; out[8]  = xz; out[12] = -(xx * eye[0] + xy * eye[1] + xz * eye[2]);
    out[1] = yx; out[5] = yy; out[9]  = yz; out[13] = -(yx * eye[0] + yy * eye[1] + yz * eye[2]);
    out[2] = zx; out[6] = zy; out[10] = zz; out[14] = -(zx * eye[0] + zy * eye[1] + zz * eye[2]);
    out[3] = 0;  out[7] = 0;  out[11] = 0;  out[15] = 1;
    return out;
  }

  function mat4Invert(m) {
    const a00 = m[0],  a01 = m[1],  a02 = m[2],  a03 = m[3];
    const a10 = m[4],  a11 = m[5],  a12 = m[6],  a13 = m[7];
    const a20 = m[8],  a21 = m[9],  a22 = m[10], a23 = m[11];
    const a30 = m[12], a31 = m[13], a32 = m[14], a33 = m[15];

    const b00 = a00 * a11 - a01 * a10;
    const b01 = a00 * a12 - a02 * a10;
    const b02 = a00 * a13 - a03 * a10;
    const b03 = a01 * a12 - a02 * a11;
    const b04 = a01 * a13 - a03 * a11;
    const b05 = a02 * a13 - a03 * a12;
    const b06 = a20 * a31 - a21 * a30;
    const b07 = a20 * a32 - a22 * a30;
    const b08 = a20 * a33 - a23 * a30;
    const b09 = a21 * a32 - a22 * a31;
    const b10 = a21 * a33 - a23 * a31;
    const b11 = a22 * a33 - a23 * a32;

    let det = b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
    if (Math.abs(det) < 1e-12) return null;
    det = 1.0 / det;

    const out = new Float32Array(16);
    out[0]  = (a11 * b11 - a12 * b10 + a13 * b09) * det;
    out[1]  = (a02 * b10 - a01 * b11 - a03 * b09) * det;
    out[2]  = (a31 * b05 - a32 * b04 + a33 * b03) * det;
    out[3]  = (a22 * b04 - a21 * b05 - a23 * b03) * det;
    out[4]  = (a12 * b08 - a10 * b11 - a13 * b07) * det;
    out[5]  = (a00 * b11 - a02 * b08 + a03 * b07) * det;
    out[6]  = (a32 * b02 - a30 * b05 - a33 * b01) * det;
    out[7]  = (a20 * b05 - a22 * b02 + a23 * b01) * det;
    out[8]  = (a10 * b10 - a11 * b08 + a13 * b06) * det;
    out[9]  = (a01 * b08 - a00 * b10 - a03 * b06) * det;
    out[10] = (a30 * b04 - a31 * b02 + a33 * b00) * det;
    out[11] = (a21 * b02 - a20 * b04 - a23 * b00) * det;
    out[12] = (a11 * b07 - a10 * b09 - a12 * b06) * det;
    out[13] = (a00 * b09 - a01 * b07 + a02 * b06) * det;
    out[14] = (a31 * b01 - a30 * b03 - a32 * b00) * det;
    out[15] = (a20 * b03 - a21 * b01 + a22 * b00) * det;
    return out;
  }

  function mat4TransformPoint(m, x, y, z) {
    const w = m[3] * x + m[7] * y + m[11] * z + m[15];
    if (Math.abs(w) < 1e-8) return null;
    return [
      (m[0] * x + m[4] * y + m[8]  * z + m[12]) / w,
      (m[1] * x + m[5] * y + m[9]  * z + m[13]) / w,
      (m[2] * x + m[6] * y + m[10] * z + m[14]) / w,
    ];
  }

  // Color Helpers
  function clamp01(v) {
    return v < 0 ? 0 : (v > 1 ? 1 : v);
  }

  function rainbowColor(t) {
    t = clamp01(t);
    const r = clamp01(1.5 - Math.abs(4.0 * t - 3.0));
    const g = clamp01(1.5 - Math.abs(4.0 * t - 2.0));
    const b = clamp01(1.5 - Math.abs(4.0 * t - 1.0));
    return [r, g, b];
  }

  function terrainCellColor(z, costNorm, shade) {
    const mode = state.terrainColorMode;
    const zt = clamp01((z - state.zMin) / Math.max(0.001, state.zMax - state.zMin));
    let r, g, b;

    if (mode === "elevation") {
      [r, g, b] = rainbowColor(zt);
    } else if (mode === "cost") {
      if (costNorm >= 0.85) {
        r = 0.94; g = 0.22; b = 0.24;
      } else if (costNorm >= 0.35) {
        const u = (costNorm - 0.35) / 0.50;
        r = 0.95; g = 0.78 - 0.50 * u; b = 0.14;
      } else if (costNorm >= 0.05) {
        const u = (costNorm - 0.05) / 0.30;
        r = 0.18 + 0.77 * u; g = 0.76 + 0.02 * u; b = 0.55 - 0.41 * u;
      } else {
        r = 0.14; g = 0.46; b = 0.48;
      }
    } else {
      // "cost_elev": elevation tinted ground + bright warning/lethal cost overlay
      const [er, eg, eb] = rainbowColor(zt);
      // Desaturate elevation slightly so paths & MPPI samples stand out clearly
      const gr = 0.18 + er * 0.50;
      const gg = 0.22 + eg * 0.50;
      const gb = 0.26 + eb * 0.50;
      if (costNorm >= 0.85) {
        r = 0.95; g = 0.20; b = 0.24;
      } else if (costNorm >= 0.15) {
        const u = clamp01((costNorm - 0.15) / 0.70);
        const wr = 0.98, wg = 0.72 - 0.46 * u, wb = 0.12;
        const blend = 0.35 + 0.60 * u;
        r = gr * (1 - blend) + wr * blend;
        g = gg * (1 - blend) + wg * blend;
        b = gb * (1 - blend) + wb * blend;
      } else {
        r = gr; g = gg; b = gb;
      }
    }

    return [clamp01(r * shade), clamp01(g * shade), clamp01(b * shade)];
  }

  function getTerrainElevation(wx, wy) {
    const t = state.terrain;
    if (!t) return null;
    const gx = (wx - t.originX) / t.resolution - 0.5;
    const gy = (wy - t.originY) / t.resolution - 0.5;
    if (gx < -0.5 || gy < -0.5 || gx > t.width - 0.5 || gy > t.height - 0.5) return null;

    const ix = Math.max(0, Math.min(t.width - 1, Math.floor(gx)));
    const iy = Math.max(0, Math.min(t.height - 1, Math.floor(gy)));
    const ix1 = Math.min(t.width - 1, ix + 1);
    const iy1 = Math.min(t.height - 1, iy + 1);
    const fx = clamp01(gx - ix);
    const fy = clamp01(gy - iy);

    const z00 = t.elev[iy  * t.width + ix];
    const z10 = t.elev[iy  * t.width + ix1];
    const z01 = t.elev[iy1 * t.width + ix];
    const z11 = t.elev[iy1 * t.width + ix1];

    if (Number.isFinite(z00) && Number.isFinite(z10) && Number.isFinite(z01) && Number.isFinite(z11)) {
      const z0 = z00 * (1 - fx) + z10 * fx;
      const z1 = z01 * (1 - fx) + z11 * fx;
      return z0 * (1 - fy) + z1 * fy;
    }
    const nx = Math.max(0, Math.min(t.width - 1, Math.round(gx)));
    const ny = Math.max(0, Math.min(t.height - 1, Math.round(gy)));
    const zn = t.elev[ny * t.width + nx];
    return Number.isFinite(zn) ? zn : null;
  }

  // =========================================================================
  // 4. Pure WebGL 3D Navigation Renderer (TerrainMap25D + MPPI + Goal Tool)
  // =========================================================================
  class NavScene3D {
    constructor(canvas) {
      this.canvas = canvas;
      this.gl = canvas.getContext("webgl", { antialias: true, alpha: false, powerPreference: "high-performance" });
      if (!this.gl) {
        console.error("WebGL not supported");
        return;
      }

      this.cam = {
        target: [0, 0, 0],
        yaw: -Math.PI * 0.75,
        pitch: 0.68,
        distance: 22,
      };
      this.lastVP = null;
      this.lastInvVP = null;

      this.buffers = {
        cloud:         { vbo: null, count: 0 },
        globalPath:    { vbo: null, count: 0 },
        optiPath:      { vbo: null, count: 0 },
        samples:       { vbo: null, count: 0 },
        terrain:       { vbo: null, count: 0 },
        markers:       { vbo: null, count: 0 },
        footprint:     { vbo: null, count: 0 },
        footprintFill: { vbo: null, count: 0 },
        floor:         { vbo: null, count: 0 },
        axes:          { vbo: null, count: 0 },
        quad:          { vbo: null, tex: null, hasData: false },
      };

      this._initShaders();
      this._initStaticGeometry();
      this._bindInteractions();
      this.resize();
    }

    _compileShader(type, src) {
      const gl = this.gl;
      const s = gl.createShader(type);
      gl.shaderSource(s, src);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
        console.error("Shader error:", gl.getShaderInfoLog(s));
      }
      return s;
    }

    _createProgram(vsSrc, fsSrc) {
      const gl = this.gl;
      const p = gl.createProgram();
      gl.attachShader(p, this._compileShader(gl.VERTEX_SHADER, vsSrc));
      gl.attachShader(p, this._compileShader(gl.FRAGMENT_SHADER, fsSrc));
      gl.linkProgram(p);
      if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
        console.error("Program link error:", gl.getProgramInfoLog(p));
      }
      return p;
    }

    _initShaders() {
      // Point Cloud Shader (Rainbow Z or Flat)
      this.progPoints = this._createProgram(
        `
        attribute vec3 a_pos;
        uniform mat4 u_mvp;
        uniform float u_pointSize;
        uniform int u_colorMode;
        uniform vec4 u_flatColor;
        uniform float u_zMin;
        uniform float u_zMax;
        varying vec4 v_color;

        vec3 turboRainbow(float t) {
          t = clamp(t, 0.0, 1.0);
          float r = clamp(1.5 - abs(4.0 * t - 3.0), 0.0, 1.0);
          float g = clamp(1.5 - abs(4.0 * t - 2.0), 0.0, 1.0);
          float b = clamp(1.5 - abs(4.0 * t - 1.0), 0.0, 1.0);
          return vec3(r, g, b);
        }

        void main() {
          gl_Position = u_mvp * vec4(a_pos, 1.0);
          gl_PointSize = u_pointSize;
          if (u_colorMode == 1) {
            float t = (a_pos.z - u_zMin) / max(0.001, u_zMax - u_zMin);
            v_color = vec4(turboRainbow(t), 0.88);
          } else {
            v_color = u_flatColor;
          }
        }
        `,
        `
        precision mediump float;
        varying vec4 v_color;
        void main() {
          vec2 c = gl_PointCoord - vec2(0.5);
          if (dot(c, c) > 0.25) discard;
          gl_FragColor = v_color;
        }
        `
      );

      // Colored Vertex Shader (used for GL_LINES & GL_TRIANGLES: xyz + rgba)
      this.progColored = this._createProgram(
        `
        attribute vec3 a_pos;
        attribute vec4 a_col;
        uniform mat4 u_mvp;
        uniform float u_alpha;
        varying vec4 v_col;
        void main() {
          gl_Position = u_mvp * vec4(a_pos, 1.0);
          v_col = vec4(a_col.rgb, a_col.a * u_alpha);
        }
        `,
        `
        precision mediump float;
        varying vec4 v_col;
        void main() {
          gl_FragColor = v_col;
        }
        `
      );

      // Flat Line Strip Shader (Paths)
      this.progFlatLine = this._createProgram(
        `
        attribute vec3 a_pos;
        uniform mat4 u_mvp;
        uniform float u_zOffset;
        void main() {
          gl_Position = u_mvp * vec4(a_pos.x, a_pos.y, a_pos.z + u_zOffset, 1.0);
        }
        `,
        `
        precision mediump float;
        uniform vec4 u_color;
        void main() {
          gl_FragColor = u_color;
        }
        `
      );

      // Textured Quad Shader (2D Occupancy / Cost Map plane in 3D)
      this.progQuad = this._createProgram(
        `
        attribute vec3 a_pos;
        attribute vec2 a_uv;
        uniform mat4 u_mvp;
        varying vec2 v_uv;
        void main() {
          gl_Position = u_mvp * vec4(a_pos, 1.0);
          v_uv = a_uv;
        }
        `,
        `
        precision mediump float;
        uniform sampler2D u_tex;
        uniform float u_alpha;
        varying vec2 v_uv;
        void main() {
          vec4 c = texture2D(u_tex, v_uv);
          gl_FragColor = vec4(c.rgb, c.a * u_alpha);
        }
        `
      );
    }

    _initStaticGeometry() {
      const gl = this.gl;

      // Ground reference grid (-40m..+40m, step 2m)
      const gridVerts = [];
      const half = 40;
      const step = 2;
      for (let i = -half; i <= half; i += step) {
        const major = (i % 10 === 0);
        const c = major ? 0.24 : 0.14;
        const a = major ? 0.75 : 0.45;
        gridVerts.push(i, -half, -0.06, c, c, c + 0.04, a,  i, half, -0.06, c, c, c + 0.04, a);
        gridVerts.push(-half, i, -0.06, c, c, c + 0.04, a,  half, i, -0.06, c, c, c + 0.04, a);
      }
      this.buffers.floor.vbo = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.floor.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(gridVerts), gl.STATIC_DRAW);
      this.buffers.floor.count = gridVerts.length / 7;

      // TF Axes (X=Red, Y=Green, Z=Blue)
      const axesVerts = new Float32Array([
        0, 0, 0,  1, 0.2, 0.2, 1,   0.9, 0, 0,  1, 0.2, 0.2, 1,
        0, 0, 0,  0.2, 1, 0.3, 1,   0, 0.9, 0,  0.2, 1, 0.3, 1,
        0, 0, 0,  0.25, 0.55, 1, 1, 0, 0, 0.9,  0.25, 0.55, 1, 1,
      ]);
      this.buffers.axes.vbo = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.axes.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, axesVerts, gl.STATIC_DRAW);
      this.buffers.axes.count = 6;

      this.buffers.markers.vbo = gl.createBuffer();
      this.buffers.footprint.vbo = gl.createBuffer();
      this.buffers.footprintFill.vbo = gl.createBuffer();
      this.buffers.quad.vbo = gl.createBuffer();
      this.buffers.quad.tex = gl.createTexture();
    }

    uploadFloat32(key, float32Array, count) {
      if (!this.gl) return;
      const gl = this.gl;
      const b = this.buffers[key];
      if (!b.vbo) b.vbo = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, b.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, float32Array, gl.DYNAMIC_DRAW);
      b.count = count;
    }

    uploadGridTexture(meta, rgbaPixels) {
      if (!this.gl) return;
      const gl = this.gl;
      const x0 = meta.originX;
      const y0 = meta.originY;
      const x1 = x0 + meta.width * meta.resolution;
      const y1 = y0 + meta.height * meta.resolution;
      const z = (typeof meta.originZ === "number" ? meta.originZ : 0) - 0.04;

      const quad = new Float32Array([
        x0, y0, z, 0, 0,
        x1, y0, z, 1, 0,
        x0, y1, z, 0, 1,
        x1, y1, z, 1, 1,
      ]);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.quad.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, quad, gl.DYNAMIC_DRAW);

      gl.bindTexture(gl.TEXTURE_2D, this.buffers.quad.tex);
      gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, meta.width, meta.height, 0, gl.RGBA, gl.UNSIGNED_BYTE, rgbaPixels);
      gl.bindTexture(gl.TEXTURE_2D, null);
      this.buffers.quad.hasData = true;
    }

    rebuildTerrainMesh() {
      if (!this.gl) return;
      const t = state.terrain;
      if (!t || t.width === 0 || t.height === 0) {
        this.uploadFloat32("terrain", new Float32Array(0), 0);
        return;
      }

      const W = t.width;
      const H = t.height;
      const res = t.resolution;
      const ox = t.originX;
      const oy = t.originY;
      const elev = t.elev;
      const cost = t.cost;

      // Track cells covered by smooth 2x2 quads so isolated / cliff cells still get rendered as tiles
      const covered = new Uint8Array(W * H);
      const verts = [];
      const maxJump = Math.max(0.65, res * 4.0);

      const pushVert = (x, y, z, r, g, b, a) => {
        verts.push(x, y, z, r, g, b, a);
      };

      const cellShade = (ix, iy, zc) => {
        const zl = ix > 0     && Number.isFinite(elev[iy * W + ix - 1]) ? elev[iy * W + ix - 1] : zc;
        const zr = ix + 1 < W && Number.isFinite(elev[iy * W + ix + 1]) ? elev[iy * W + ix + 1] : zc;
        const zd = iy > 0     && Number.isFinite(elev[(iy - 1) * W + ix]) ? elev[(iy - 1) * W + ix] : zc;
        const zu = iy + 1 < H && Number.isFinite(elev[(iy + 1) * W + ix]) ? elev[(iy + 1) * W + ix] : zc;
        const dzdx = (zr - zl) / (2 * res);
        const dzdy = (zu - zd) / (2 * res);
        const invLen = 1.0 / Math.hypot(-dzdx, -dzdy, 1.0);
        // Directional light from (+0.4, +0.3, +0.86)
        const ndotl = (-dzdx * 0.40 - dzdy * 0.30 + 0.86) * invLen;
        return 0.65 + 0.42 * clamp01(ndotl);
      };

      // 1. Smooth connected 2x2 quads
      for (let y = 0; y < H - 1; y++) {
        const wy0 = oy + (y + 0.5) * res;
        const wy1 = oy + (y + 1.5) * res;
        const row0 = y * W;
        const row1 = (y + 1) * W;
        for (let x = 0; x < W - 1; x++) {
          const i00 = row0 + x;
          const i10 = row0 + x + 1;
          const i01 = row1 + x;
          const i11 = row1 + x + 1;

          const z00 = elev[i00], z10 = elev[i10], z01 = elev[i01], z11 = elev[i11];
          if (!Number.isFinite(z00) || !Number.isFinite(z10) || !Number.isFinite(z01) || !Number.isFinite(z11)) {
            continue;
          }
          const zLo = Math.min(z00, z10, z01, z11);
          const zHi = Math.max(z00, z10, z01, z11);
          if (zHi - zLo > maxJump) continue;

          covered[i00] = 1; covered[i10] = 1; covered[i01] = 1; covered[i11] = 1;

          const wx0 = ox + (x + 0.5) * res;
          const wx1 = ox + (x + 1.5) * res;

          const c00 = terrainCellColor(z00, cost[i00] / 100.0, cellShade(x,     y,     z00));
          const c10 = terrainCellColor(z10, cost[i10] / 100.0, cellShade(x + 1, y,     z10));
          const c01 = terrainCellColor(z01, cost[i01] / 100.0, cellShade(x,     y + 1, z01));
          const c11 = terrainCellColor(z11, cost[i11] / 100.0, cellShade(x + 1, y + 1, z11));

          // Triangle 1: (00, 10, 11)
          pushVert(wx0, wy0, z00, c00[0], c00[1], c00[2], 1.0);
          pushVert(wx1, wy0, z10, c10[0], c10[1], c10[2], 1.0);
          pushVert(wx1, wy1, z11, c11[0], c11[1], c11[2], 1.0);
          // Triangle 2: (00, 11, 01)
          pushVert(wx0, wy0, z00, c00[0], c00[1], c00[2], 1.0);
          pushVert(wx1, wy1, z11, c11[0], c11[1], c11[2], 1.0);
          pushVert(wx0, wy1, z01, c01[0], c01[1], c01[2], 1.0);
        }
      }

      // 2. Render isolated or cliff-edge valid cells (and high-cost obstacle cells) as crisp tiles
      const half = res * 0.48;
      for (let y = 0; y < H; y++) {
        const wy = oy + (y + 0.5) * res;
        const row = y * W;
        for (let x = 0; x < W; x++) {
          const idx = row + x;
          if (covered[idx]) continue;
          const z = elev[idx];
          const cn = cost[idx] / 100.0;
          const hasElev = Number.isFinite(z);
          if (!hasElev && cn < 0.85) continue;
          const zDraw = hasElev ? z : t.baseZ;
          const wx = ox + (x + 0.5) * res;
          const c = terrainCellColor(zDraw, cn, 0.92);
          const x0 = wx - half, x1 = wx + half;
          const y0 = wy - half, y1 = wy + half;
          pushVert(x0, y0, zDraw, c[0], c[1], c[2], 1.0);
          pushVert(x1, y0, zDraw, c[0], c[1], c[2], 1.0);
          pushVert(x1, y1, zDraw, c[0], c[1], c[2], 1.0);
          pushVert(x0, y0, zDraw, c[0], c[1], c[2], 1.0);
          pushVert(x1, y1, zDraw, c[0], c[1], c[2], 1.0);
          pushVert(x0, y1, zDraw, c[0], c[1], c[2], 1.0);
        }
      }

      const arr = new Float32Array(verts);
      this.uploadFloat32("terrain", arr, arr.length / 7);
    }

    resetCamera(center) {
      this.cam.target = [center[0], center[1], center[2]];
      this.cam.yaw = -Math.PI * 0.75;
      this.cam.pitch = state.cameraMode === "topdown" ? Math.PI * 0.495 : 0.68;
      this.cam.distance = 22;
    }

    clearAll() {
      const empty = new Float32Array(0);
      this.uploadFloat32("cloud", empty, 0);
      this.uploadFloat32("globalPath", empty, 0);
      this.uploadFloat32("optiPath", empty, 0);
      this.uploadFloat32("samples", empty, 0);
      this.uploadFloat32("terrain", empty, 0);
      this.buffers.quad.hasData = false;
    }

    resize() {
      if (!this.gl) return;
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const w = Math.max(1, Math.floor(this.canvas.clientWidth * dpr));
      const h = Math.max(1, Math.floor(this.canvas.clientHeight * dpr));
      if (this.canvas.width !== w || this.canvas.height !== h) {
        this.canvas.width = w;
        this.canvas.height = h;
      }
    }

    raycastWorld(clientX, clientY, fallbackZ, forcePlane = false) {
      if (!this.lastInvVP) return null;
      const rect = this.canvas.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) return null;
      const ndcX = ((clientX - rect.left) / rect.width) * 2 - 1;
      const ndcY = 1 - ((clientY - rect.top) / rect.height) * 2;

      const pNear = mat4TransformPoint(this.lastInvVP, ndcX, ndcY, -1);
      const pFar  = mat4TransformPoint(this.lastInvVP, ndcX, ndcY,  1);
      if (!pNear || !pFar) return null;

      let dx = pFar[0] - pNear[0];
      let dy = pFar[1] - pNear[1];
      let dz = pFar[2] - pNear[2];
      const len = Math.hypot(dx, dy, dz);
      if (len < 1e-6) return null;
      dx /= len; dy /= len; dz /= len;

      // 1. Try raymarching against 3D TerrainMap25D if loaded (skip when placing Abs Z on horizontal plane)
      const t = state.terrain;
      if (!forcePlane && t && Math.abs(dz) > 1e-4) {
        const minX = t.originX, maxX = t.originX + t.width * t.resolution;
        const minY = t.originY, maxY = t.originY + t.height * t.resolution;
        const step = Math.max(0.08, t.resolution * 0.6);
        const maxDist = Math.min(250, this.cam.distance * 4.5 + 30);
        let prevDist = 0;
        let prevAbove = true;
        let hasPrev = false;

        for (let d = 0.2; d <= maxDist; d += step) {
          const rx = pNear[0] + dx * d;
          const ry = pNear[1] + dy * d;
          const rz = pNear[2] + dz * d;
          if (rx < minX || rx > maxX || ry < minY || ry > maxY) {
            hasPrev = false;
            continue;
          }
          const ez = getTerrainElevation(rx, ry);
          if (ez === null) {
            hasPrev = false;
            continue;
          }
          const above = rz > ez;
          if (hasPrev && prevAbove && !above) {
            // Binary refinement
            let lo = prevDist, hi = d;
            for (let it = 0; it < 7; it++) {
              const mid = 0.5 * (lo + hi);
              const mx = pNear[0] + dx * mid;
              const my = pNear[1] + dy * mid;
              const mz = pNear[2] + dz * mid;
              const mez = getTerrainElevation(mx, my);
              if (mez !== null && mz <= mez) hi = mid;
              else lo = mid;
            }
            const hx = pNear[0] + dx * hi;
            const hy = pNear[1] + dy * hi;
            const hez = getTerrainElevation(hx, hy);
            return [hx, hy, hez !== null ? hez : (pNear[2] + dz * hi)];
          }
          prevDist = d;
          prevAbove = above;
          hasPrev = true;
        }
      }

      // 2. Fallback: intersect horizontal plane z = fallbackZ
      const zPlane = Number.isFinite(fallbackZ) ? fallbackZ : (state.robotPos[2] || 0);
      if (Math.abs(dz) < 1e-5) return null;
      const dist = (zPlane - pNear[2]) / dz;
      if (dist <= 0 || dist > 500) return null;
      const hx = pNear[0] + dx * dist;
      const hy = pNear[1] + dy * dist;
      if (forcePlane) return [hx, hy, zPlane];
      const hez = getTerrainElevation(hx, hy);
      return [hx, hy, hez !== null ? hez : zPlane];
    }

    _pan(dx, dy) {
      const scale = this.cam.distance * 0.0018;
      const isTopDown = (state.cameraMode === "topdown" || state.followMode === "topdown");
      const yaw = isTopDown ? -Math.PI * 0.5 : this.cam.yaw;
      const sinY = Math.sin(yaw);
      const cosY = Math.cos(yaw);
      const rx = -sinY, ry = cosY;
      const fx = -cosY, fy = -sinY;
      this.cam.target[0] += (-dx * rx + dy * fx) * scale;
      this.cam.target[1] += (-dx * ry + dy * fy) * scale;
    }

    _orbit(dx, dy) {
      if (state.cameraMode === "topdown" || state.followMode === "topdown") {
        this._pan(dx, dy);
        return;
      }
      this.cam.yaw -= dx * 0.006;
      this.cam.pitch = Math.max(-1.45, Math.min(1.55, this.cam.pitch + dy * 0.006));
    }

    _zoom(factor) {
      this.cam.distance = Math.max(1.5, Math.min(350, this.cam.distance * factor));
    }

    _bindInteractions() {
      const c = this.canvas;
      let dragging = false;
      let goalDragging = false;
      let mode = "orbit";
      let lastX = 0, lastY = 0;

      c.addEventListener("contextmenu", (e) => e.preventDefault());

      c.addEventListener("mousedown", (e) => {
        if (state.goalMode && e.button === 0 && !e.shiftKey) {
          const isAbs = (state.goalZMode === "abs");
          const hit = this.raycastWorld(e.clientX, e.clientY, isAbs ? state.goalZ : state.robotPos[2], isAbs);
          if (hit) {
            const gz = computeGoalHeight(hit[0], hit[1], hit[2]);
            goalDragging = true;
            state.goalPreview = { x: hit[0], y: hit[1], z: gz, yaw: state.robotYaw || 0 };
          }
          return;
        }
        dragging = true;
        lastX = e.clientX;
        lastY = e.clientY;
        mode = (e.button === 2 || e.button === 1 || e.shiftKey) ? "pan" : "orbit";
      });

      window.addEventListener("mousemove", (e) => {
        if (goalDragging && state.goalPreview) {
          const hit = this.raycastWorld(e.clientX, e.clientY, state.goalPreview.z, true);
          if (hit) {
            const dx = hit[0] - state.goalPreview.x;
            const dy = hit[1] - state.goalPreview.y;
            if (Math.hypot(dx, dy) > 0.12) {
              state.goalPreview.yaw = Math.atan2(dy, dx);
            }
          }
          return;
        }
        if (!dragging) return;
        const dx = e.clientX - lastX;
        const dy = e.clientY - lastY;
        lastX = e.clientX;
        lastY = e.clientY;
        if (mode === "pan") this._pan(dx, dy);
        else this._orbit(dx, dy);
      });

      window.addEventListener("mouseup", () => {
        if (goalDragging && state.goalPreview) {
          const g = state.goalPreview;
          goalDragging = false;
          state.goalPreview = null;
          submitInteractiveGoal(g.x, g.y, g.z, g.yaw);
          setGoalMode(false);
        }
        dragging = false;
      });

      c.addEventListener("wheel", (e) => {
        e.preventDefault();
        if (state.goalMode && (e.shiftKey || goalDragging)) {
          const step = e.deltaY < 0 ? 0.1 : -0.1;
          if (state.goalZMode === "terrain") setGoalZMode("abs", true);
          setGoalZ(state.goalZ + step);
          if (state.goalPreview) {
            state.goalPreview.z = computeGoalHeight(state.goalPreview.x, state.goalPreview.y, state.goalPreview.z);
          }
          return;
        }
        this._zoom(e.deltaY > 0 ? 1.12 : 0.89);
      }, { passive: false });

      // Touch support (Goal tap-drag when in goalMode; else 1-finger orbit / 2-finger pinch+pan)
      let lastTouchDist = 0;
      let lastTouchCenter = null;
      let lastTapTime = 0;

      c.addEventListener("touchstart", (e) => {
        e.preventDefault();
        if (state.goalMode && e.touches.length === 1) {
          const isAbs = (state.goalZMode === "abs");
          const hit = this.raycastWorld(e.touches[0].clientX, e.touches[0].clientY, isAbs ? state.goalZ : state.robotPos[2], isAbs);
          if (hit) {
            const gz = computeGoalHeight(hit[0], hit[1], hit[2]);
            goalDragging = true;
            state.goalPreview = { x: hit[0], y: hit[1], z: gz, yaw: state.robotYaw || 0 };
          }
          return;
        }
        if (e.touches.length === 1) {
          const now = Date.now();
          if (now - lastTapTime < 280) {
            this.resetCamera(state.robotPos);
            lastTapTime = 0;
          } else {
            lastTapTime = now;
          }
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
        } else if (e.touches.length === 2) {
          goalDragging = false;
          state.goalPreview = null;
          lastTapTime = 0;
          const t0 = e.touches[0], t1 = e.touches[1];
          lastTouchDist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
          lastTouchCenter = [(t0.clientX + t1.clientX) / 2, (t0.clientY + t1.clientY) / 2];
        }
      }, { passive: false });

      c.addEventListener("touchmove", (e) => {
        e.preventDefault();
        if (goalDragging && state.goalPreview && e.touches.length === 1) {
          const hit = this.raycastWorld(e.touches[0].clientX, e.touches[0].clientY, state.goalPreview.z);
          if (hit) {
            const dx = hit[0] - state.goalPreview.x;
            const dy = hit[1] - state.goalPreview.y;
            if (Math.hypot(dx, dy) > 0.12) {
              state.goalPreview.yaw = Math.atan2(dy, dx);
            }
          }
          return;
        }
        if (e.touches.length === 1) {
          const dx = e.touches[0].clientX - lastX;
          const dy = e.touches[0].clientY - lastY;
          if (Math.hypot(dx, dy) > 4) lastTapTime = 0;
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
          this._orbit(dx, dy);
        } else if (e.touches.length === 2) {
          const t0 = e.touches[0], t1 = e.touches[1];
          const dist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
          const center = [(t0.clientX + t1.clientX) / 2, (t0.clientY + t1.clientY) / 2];
          if (lastTouchDist > 0) this._zoom(lastTouchDist / Math.max(1, dist));
          if (lastTouchCenter) this._pan(center[0] - lastTouchCenter[0], center[1] - lastTouchCenter[1]);
          lastTouchDist = dist;
          lastTouchCenter = center;
        }
      }, { passive: false });

      c.addEventListener("touchend", (e) => {
        if (goalDragging && state.goalPreview && e.touches.length === 0) {
          const g = state.goalPreview;
          goalDragging = false;
          state.goalPreview = null;
          submitInteractiveGoal(g.x, g.y, g.z, g.yaw);
          setGoalMode(false);
          return;
        }
        if (e.touches.length === 1) {
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
        }
        lastTouchDist = 0;
        lastTouchCenter = null;
      });
    }

    _appendPoseMarkerLines(verts, pose, radius, arrowLen, r, g, b, a, verticalPin) {
      const x = pose.x, y = pose.y, z = (pose.z || 0) + 0.05;
      const yaw = pose.yaw || 0;
      const segs = 20;
      const pushSeg = (x0, y0, z0, x1, y1, z1) => {
        verts.push(x0, y0, z0, r, g, b, a, x1, y1, z1, r, g, b, a);
      };

      // Ring
      for (let i = 0; i < segs; i++) {
        const a0 = (i / segs) * Math.PI * 2;
        const a1 = ((i + 1) / segs) * Math.PI * 2;
        pushSeg(
          x + Math.cos(a0) * radius, y + Math.sin(a0) * radius, z,
          x + Math.cos(a1) * radius, y + Math.sin(a1) * radius, z
        );
      }

      // Vertical pin & aerial altitude drop-line to ground
      const ez = getTerrainElevation(x, y);
      const groundZ = (ez !== null ? ez : 0.0) + 0.03;
      if (z > groundZ + 0.12) {
        // Drop-line from aerial goal down to ground + ground footprint ring
        const da = a * 0.65;
        verts.push(x, y, groundZ, r, g, b, da, x, y, z, r, g, b, da);
        const gr = radius * 0.65;
        for (let i = 0; i < 12; i++) {
          const a0 = (i / 12) * Math.PI * 2;
          const a1 = ((i + 1) / 12) * Math.PI * 2;
          verts.push(
            x + Math.cos(a0) * gr, y + Math.sin(a0) * gr, groundZ, r, g, b, da * 0.75,
            x + Math.cos(a1) * gr, y + Math.sin(a1) * gr, groundZ, r, g, b, da * 0.75
          );
        }
      }
      if (verticalPin) {
        pushSeg(x, y, z, x, y, z + 0.75);
      }

      // Heading arrow shaft & head
      const tipX = x + Math.cos(yaw) * arrowLen;
      const tipY = y + Math.sin(yaw) * arrowLen;
      pushSeg(x, y, z, tipX, tipY, z);
      const headLen = arrowLen * 0.34;
      const leftA = yaw + 2.55;
      const rightA = yaw - 2.55;
      pushSeg(tipX, tipY, z, tipX + Math.cos(leftA) * headLen, tipY + Math.sin(leftA) * headLen, z);
      pushSeg(tipX, tipY, z, tipX + Math.cos(rightA) * headLen, tipY + Math.sin(rightA) * headLen, z);
    }

    _drawGoalMarkers(vp) {
      const verts = [];
      if (state.layers.goals) {
        if (state.nav.sub_goal) {
          this._appendPoseMarkerLines(verts, state.nav.sub_goal, 0.25, 0.65, 0.96, 0.42, 0.85, 0.95, false);
        }
        if (state.nav.goal) {
          this._appendPoseMarkerLines(verts, state.nav.goal, 0.42, 1.05, 0.98, 0.72, 0.14, 1.0, true);
        }
      }
      if (state.goalPreview) {
        this._appendPoseMarkerLines(verts, state.goalPreview, 0.48, 1.25, 0.16, 0.96, 0.56, 1.0, true);
      }
      if (verts.length === 0) return;

      const gl = this.gl;
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.markers.vbo);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(verts), gl.DYNAMIC_DRAW);
      this.buffers.markers.count = verts.length / 7;
      this._drawColored(this.buffers.markers, vp, 1.0, gl.LINES);
    }

    _drawFootprint(vp) {
      if (!state.hasPose || !state.layers.footprint || !state.footprint) return;
      const fp = state.footprint;
      const gl = this.gl;
      const mvp = mat4Multiply(vp, state.mapPose);
      const z = 0.05;
      const active = fp.enable !== false;
      const fillCol  = active ? [0.13, 0.83, 0.93, 0.18] : [0.58, 0.64, 0.72, 0.12];
      const edgeCol  = active ? [0.15, 0.90, 1.00, 1.0]  : [0.64, 0.70, 0.78, 0.85];
      const frontCol = active ? [0.25, 1.00, 0.55, 1.0]  : [0.95, 0.75, 0.30, 0.90];

      const isCircle = (fp.shape === "circle") || !Array.isArray(fp.points) || fp.points.length < 3;
      const fillVerts = [];
      const lines = [];
      const pushSeg = (x0, y0, x1, y1, col) => {
        lines.push(x0, y0, z + 0.005, col[0], col[1], col[2], col[3]);
        lines.push(x1, y1, z + 0.005, col[0], col[1], col[2], col[3]);
      };

      if (isCircle) {
        const rad = Number(fp.radius) || 0;
        if (rad <= 1e-4) return;
        const segs = 36;
        for (let i = 0; i < segs; i++) {
          const a0 = (i / segs) * Math.PI * 2;
          const a1 = ((i + 1) / segs) * Math.PI * 2;
          const x0 = Math.cos(a0) * rad, y0 = Math.sin(a0) * rad;
          const x1 = Math.cos(a1) * rad, y1 = Math.sin(a1) * rad;
          fillVerts.push(
            0,  0,  z, fillCol[0], fillCol[1], fillCol[2], fillCol[3],
            x0, y0, z, fillCol[0], fillCol[1], fillCol[2], fillCol[3],
            x1, y1, z, fillCol[0], fillCol[1], fillCol[2], fillCol[3]
          );
          // Highlight front arc (~+-30 deg around +X) in green
          const midA = 0.5 * (a0 + a1);
          const isFrontArc = (midA <= 0.52 || midA >= Math.PI * 2 - 0.52);
          pushSeg(x0, y0, x1, y1, isFrontArc ? frontCol : edgeCol);
        }
        // Forward heading line + chevron
        pushSeg(0, 0, rad * 0.95, 0, frontCol);
        pushSeg(rad * 0.62,  rad * 0.24, rad * 0.92, 0, frontCol);
        pushSeg(rad * 0.62, -rad * 0.24, rad * 0.92, 0, frontCol);
      } else {
        const pts = fp.points;
        const n = pts.length;
        // Centroid for triangle-fan fill
        let cx = 0, cy = 0, maxX = -1e9, minY = 1e9, maxY = -1e9;
        for (let i = 0; i < n; i++) {
          const px = Number(pts[i][0]) || 0;
          const py = Number(pts[i][1]) || 0;
          cx += px; cy += py;
          if (px > maxX) maxX = px;
          if (py < minY) minY = py;
          if (py > maxY) maxY = py;
        }
        cx /= n; cy /= n;

        for (let i = 0; i < n; i++) {
          const p0 = pts[i];
          const p1 = pts[(i + 1) % n];
          const x0 = Number(p0[0]) || 0, y0 = Number(p0[1]) || 0;
          const x1 = Number(p1[0]) || 0, y1 = Number(p1[1]) || 0;
          fillVerts.push(
            cx, cy, z, fillCol[0], fillCol[1], fillCol[2], fillCol[3],
            x0, y0, z, fillCol[0], fillCol[1], fillCol[2], fillCol[3],
            x1, y1, z, fillCol[0], fillCol[1], fillCol[2], fillCol[3]
          );
          const isFrontEdge = (x0 >= maxX - 0.02 && x1 >= maxX - 0.02);
          pushSeg(x0, y0, x1, y1, isFrontEdge ? frontCol : edgeCol);
        }
        // Subtle forward chevron toward +X
        const midY = 0.5 * (minY + maxY);
        const halfW = 0.24 * Math.max(0.1, maxY - minY);
        const tipX = maxX * 0.88;
        const baseX = cx + (maxX - cx) * 0.42;
        pushSeg(baseX, midY + halfW, tipX, midY, frontCol);
        pushSeg(baseX, midY - halfW, tipX, midY, frontCol);
      }

      if (fillVerts.length > 0) {
        gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.footprintFill.vbo);
        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(fillVerts), gl.DYNAMIC_DRAW);
        this.buffers.footprintFill.count = fillVerts.length / 7;
        gl.depthMask(false);
        this._drawColored(this.buffers.footprintFill, mvp, 1.0, gl.TRIANGLES);
        gl.depthMask(true);
      }
      if (lines.length > 0) {
        gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.footprint.vbo);
        gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(lines), gl.DYNAMIC_DRAW);
        this.buffers.footprint.count = lines.length / 7;
        this._drawColored(this.buffers.footprint, mvp, 1.0, gl.LINES);
      }
    }

    render() {
      if (!this.gl || this.canvas.clientWidth === 0 || this.canvas.clientHeight === 0) return;
      this.resize();
      const gl = this.gl;

      if (state.hasPose && (state.followMode === "lookat" || state.followMode === "topdown")) {
        this.cam.target[0] = state.robotPos[0];
        this.cam.target[1] = state.robotPos[1];
        this.cam.target[2] = state.robotPos[2];
      }

      const isTopDown = (state.cameraMode === "topdown" || state.followMode === "topdown");
      const pitch = isTopDown ? Math.PI * 0.495 : this.cam.pitch;
      const yaw = isTopDown ? -Math.PI * 0.5 : this.cam.yaw;

      const cosP = Math.cos(pitch);
      const eye = [
        this.cam.target[0] + this.cam.distance * cosP * Math.cos(yaw),
        this.cam.target[1] + this.cam.distance * cosP * Math.sin(yaw),
        this.cam.target[2] + this.cam.distance * Math.sin(pitch),
      ];

      const aspect = this.canvas.width / Math.max(1, this.canvas.height);
      const proj = mat4Perspective(Math.PI / 3.2, aspect, 0.1, 1000.0);
      const view = mat4LookAt(eye, this.cam.target, [0, 0, 1]);
      const vp = mat4Multiply(proj, view);
      this.lastVP = vp;
      this.lastInvVP = mat4Invert(vp);

      gl.viewport(0, 0, this.canvas.width, this.canvas.height);
      gl.clearColor(0.055, 0.070, 0.095, 1.0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.enable(gl.DEPTH_TEST);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);

      // 1. Ground Reference Grid
      if (state.layers.floor) {
        this._drawColored(this.buffers.floor, vp, 1.0, gl.LINES);
      }

      // 2. 2D Occupancy/Cost Map Plane
      if (state.layers.grid2d && this.buffers.quad.hasData) {
        this._drawGridQuad(vp, 0.65);
      }

      // 3. 3D TerrainMap25D Mesh
      if (state.layers.terrain && this.buffers.terrain.count > 0) {
        this._drawColored(this.buffers.terrain, vp, state.terrainAlpha, gl.TRIANGLES);
      }

      // 4. 3D PointCloud2
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const ptSz = state.pointSize * dpr;
      if (state.layers.cloud && this.buffers.cloud.count > 0) {
        this._drawPoints(this.buffers.cloud, vp, ptSz, 1, [1, 1, 1, 0.9]);
      }

      // 5. MPPI Sample Trajectories
      if (state.layers.samples && this.buffers.samples.count > 0) {
        this._drawColored(this.buffers.samples, vp, state.sampleAlpha, gl.LINES);
      }

      // 6. Global Path (Cyan) & Optimal MPC Path (Bright Green)
      if (state.layers.globalPath && this.buffers.globalPath.count >= 2) {
        this._drawFlatLineStrip(this.buffers.globalPath, vp, [0.10, 0.85, 0.98, 0.95], 0.06);
      }
      if (state.layers.opti && this.buffers.optiPath.count >= 2) {
        this._drawFlatLineStrip(this.buffers.optiPath, vp, [0.16, 0.98, 0.44, 1.0], 0.09);
      }

      // 7. Goal, Sub-Goal & Interactive Preview Markers
      this._drawGoalMarkers(vp);

      // 7.5 Robot Footprint Rectangle (base_link frame)
      this._drawFootprint(vp);

      // 8. TF Axes (map origin & robot base_link)
      if (state.layers.axes) {
        this._drawColored(this.buffers.axes, vp, 0.75, gl.LINES);
        if (state.hasPose) {
          const mvpMap = mat4Multiply(vp, state.mapPose);
          this._drawColored(this.buffers.axes, mvpMap, 1.0, gl.LINES);
        }
      }
    }

    _drawPoints(buf, mvp, pointSize, colorMode, flatColor) {
      const gl = this.gl;
      const p = this.progPoints;
      gl.useProgram(p);
      gl.uniformMatrix4fv(gl.getUniformLocation(p, "u_mvp"), false, mvp);
      gl.uniform1f(gl.getUniformLocation(p, "u_pointSize"), pointSize);
      gl.uniform1i(gl.getUniformLocation(p, "u_colorMode"), colorMode);
      gl.uniform4fv(gl.getUniformLocation(p, "u_flatColor"), flatColor);
      gl.uniform1f(gl.getUniformLocation(p, "u_zMin"), state.zMin);
      gl.uniform1f(gl.getUniformLocation(p, "u_zMax"), state.zMax);

      gl.bindBuffer(gl.ARRAY_BUFFER, buf.vbo);
      const loc = gl.getAttribLocation(p, "a_pos");
      gl.enableVertexAttribArray(loc);
      gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 0, 0);
      gl.drawArrays(gl.POINTS, 0, buf.count);
      gl.disableVertexAttribArray(loc);
    }

    _drawColored(buf, mvp, alpha, primitive) {
      const gl = this.gl;
      const p = this.progColored;
      gl.useProgram(p);
      gl.uniformMatrix4fv(gl.getUniformLocation(p, "u_mvp"), false, mvp);
      gl.uniform1f(gl.getUniformLocation(p, "u_alpha"), alpha);

      gl.bindBuffer(gl.ARRAY_BUFFER, buf.vbo);
      const posLoc = gl.getAttribLocation(p, "a_pos");
      const colLoc = gl.getAttribLocation(p, "a_col");
      gl.enableVertexAttribArray(posLoc);
      gl.enableVertexAttribArray(colLoc);
      gl.vertexAttribPointer(posLoc, 3, gl.FLOAT, false, 28, 0);
      gl.vertexAttribPointer(colLoc, 4, gl.FLOAT, false, 28, 12);
      gl.drawArrays(primitive, 0, buf.count);
      gl.disableVertexAttribArray(posLoc);
      gl.disableVertexAttribArray(colLoc);
    }

    _drawFlatLineStrip(buf, mvp, color, zOffset = 0.0) {
      const gl = this.gl;
      const p = this.progFlatLine;
      gl.useProgram(p);
      gl.uniformMatrix4fv(gl.getUniformLocation(p, "u_mvp"), false, mvp);
      gl.uniform1f(gl.getUniformLocation(p, "u_zOffset"), zOffset);
      gl.uniform4fv(gl.getUniformLocation(p, "u_color"), color);

      gl.bindBuffer(gl.ARRAY_BUFFER, buf.vbo);
      const loc = gl.getAttribLocation(p, "a_pos");
      gl.enableVertexAttribArray(loc);
      gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 0, 0);
      gl.drawArrays(gl.LINE_STRIP, 0, buf.count);
      gl.disableVertexAttribArray(loc);
    }

    _drawGridQuad(mvp, alpha) {
      const gl = this.gl;
      const p = this.progQuad;
      gl.useProgram(p);
      gl.uniformMatrix4fv(gl.getUniformLocation(p, "u_mvp"), false, mvp);
      gl.uniform1f(gl.getUniformLocation(p, "u_alpha"), alpha);

      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, this.buffers.quad.tex);
      gl.uniform1i(gl.getUniformLocation(p, "u_tex"), 0);

      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers.quad.vbo);
      const posLoc = gl.getAttribLocation(p, "a_pos");
      const uvLoc = gl.getAttribLocation(p, "a_uv");
      gl.enableVertexAttribArray(posLoc);
      gl.enableVertexAttribArray(uvLoc);
      gl.vertexAttribPointer(posLoc, 3, gl.FLOAT, false, 20, 0);
      gl.vertexAttribPointer(uvLoc, 2, gl.FLOAT, false, 20, 12);
      gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      gl.disableVertexAttribArray(posLoc);
      gl.disableVertexAttribArray(uvLoc);
    }
  }

  // =========================================================================
  // 5. Interactive 2D Grid Renderer (OccupancyGrid / TerrainMap25D + Goal Tool)
  // =========================================================================
  class GridMap2D {
    constructor(canvas) {
      this.canvas = canvas;
      this.ctx = canvas.getContext("2d");
      this.offscreen = document.createElement("canvas");
      this.offCtx = this.offscreen.getContext("2d");
      this.meta = null;
      this.sourceLabel = "";
      this.scale = 1.0;
      this.offsetX = 0;
      this.offsetY = 0;
      this.initializedView = false;
      this._bindInteractions();
    }

    updateMap(meta, rgbaBottomUp, sourceLabel = "OccupancyGrid") {
      this.meta = meta;
      this.sourceLabel = sourceLabel;
      this.offscreen.width = meta.width;
      this.offscreen.height = meta.height;
      const imgData = this.offCtx.createImageData(meta.width, meta.height);
      const rowBytes = meta.width * 4;
      for (let y = 0; y < meta.height; y++) {
        const srcRow = (meta.height - 1 - y) * rowBytes;
        const dstRow = y * rowBytes;
        imgData.data.set(rgbaBottomUp.subarray(srcRow, srcRow + rowBytes), dstRow);
      }
      this.offCtx.putImageData(imgData, 0, 0);

      document.getElementById("grid-info").textContent =
        `${sourceLabel} | ${meta.width}x${meta.height} | Res: ${meta.resolution.toFixed(3)} m/px | Origin: (${meta.originX.toFixed(2)}, ${meta.originY.toFixed(2)})`;

      if (!this.initializedView) {
        this.fitToView();
        this.initializedView = true;
      }
    }

    resize() {
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const w = Math.max(1, Math.floor(this.canvas.clientWidth * dpr));
      const h = Math.max(1, Math.floor(this.canvas.clientHeight * dpr));
      if (this.canvas.width !== w || this.canvas.height !== h) {
        this.canvas.width = w;
        this.canvas.height = h;
      }
    }

    fitToView() {
      this.resize();
      if (!this.meta) return;
      const pad = 24;
      const sx = (this.canvas.width - pad * 2) / this.meta.width;
      const sy = (this.canvas.height - pad * 2) / this.meta.height;
      this.scale = Math.max(0.1, Math.min(sx, sy));
      this.offsetX = (this.canvas.width - this.meta.width * this.scale) * 0.5;
      this.offsetY = (this.canvas.height - this.meta.height * this.scale) * 0.5;
    }

    clear() {
      this.meta = null;
      this.initializedView = false;
      this.offscreen.width = 1;
      this.offscreen.height = 1;
      this.offCtx.clearRect(0, 0, 1, 1);
      this.ctx.fillStyle = "#161b24";
      this.ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);
      document.getElementById("grid-info").textContent = "Waiting for OccupancyGrid or TerrainMap25D...";
    }

    worldToCanvas(wx, wy) {
      const gx = (wx - this.meta.originX) / this.meta.resolution;
      const gy = this.meta.height - (wy - this.meta.originY) / this.meta.resolution;
      return [this.offsetX + gx * this.scale, this.offsetY + gy * this.scale];
    }

    clientToWorld(clientX, clientY) {
      if (!this.meta) return null;
      const rect = this.canvas.getBoundingClientRect();
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const cx = (clientX - rect.left) * dpr;
      const cy = (clientY - rect.top) * dpr;
      const gx = (cx - this.offsetX) / this.scale;
      const gy = (cy - this.offsetY) / this.scale;
      const wx = this.meta.originX + gx * this.meta.resolution;
      const wy = this.meta.originY + (this.meta.height - gy) * this.meta.resolution;
      const ez = getTerrainElevation(wx, wy);
      return [wx, wy, ez !== null ? ez : (state.robotPos[2] || 0)];
    }

    _drawArrow2D(ctx, wx, wy, yaw, fill, stroke, radius = 10) {
      const [cx, cy] = this.worldToCanvas(wx, wy);
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate(-yaw);
      ctx.fillStyle = fill;
      ctx.strokeStyle = stroke;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(radius * 1.3, 0);
      ctx.lineTo(-radius * 0.8, -radius * 0.7);
      ctx.lineTo(-radius * 0.35, 0);
      ctx.lineTo(-radius * 0.8, radius * 0.7);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    render() {
      if (this.canvas.clientWidth === 0 || this.canvas.clientHeight === 0) return;
      this.resize();
      const ctx = this.ctx;
      ctx.fillStyle = "#161b24";
      ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);

      if (!this.meta) return;

      ctx.save();
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(this.offscreen, this.offsetX, this.offsetY, this.meta.width * this.scale, this.meta.height * this.scale);
      ctx.restore();

      // 1. MPPI Sample Paths in 2D
      if (state.layers.samples && state.sampleVerts && state.sampleVerts.length >= 14) {
        const sv = state.sampleVerts;
        ctx.save();
        ctx.lineWidth = 1.2;
        ctx.globalAlpha = state.sampleAlpha * 0.85;
        // Draw segments (stride 14 floats = 2 vertices)
        for (let i = 0; i + 13 < sv.length; i += 14) {
          const [x0, y0] = this.worldToCanvas(sv[i], sv[i + 1]);
          const [x1, y1] = this.worldToCanvas(sv[i + 7], sv[i + 8]);
          const r = Math.round(clamp01(sv[i + 3]) * 255);
          const g = Math.round(clamp01(sv[i + 4]) * 255);
          const b = Math.round(clamp01(sv[i + 5]) * 255);
          ctx.strokeStyle = `rgb(${r},${g},${b})`;
          ctx.beginPath();
          ctx.moveTo(x0, y0);
          ctx.lineTo(x1, y1);
          ctx.stroke();
        }
        ctx.restore();
      }

      // 2. Global Path (Cyan)
      if (state.layers.globalPath && state.globalPathData && state.globalPathData.length >= 6) {
        ctx.beginPath();
        for (let i = 0; i < state.globalPathData.length; i += 3) {
          const [cx, cy] = this.worldToCanvas(state.globalPathData[i], state.globalPathData[i + 1]);
          if (i === 0) ctx.moveTo(cx, cy);
          else ctx.lineTo(cx, cy);
        }
        ctx.strokeStyle = "#19d8f5";
        ctx.lineWidth = 2.4;
        ctx.stroke();
      }

      // 3. Optimal MPC Path (Bright Green)
      if (state.layers.opti && state.optiPathData && state.optiPathData.length >= 6) {
        ctx.beginPath();
        for (let i = 0; i < state.optiPathData.length; i += 3) {
          const [cx, cy] = this.worldToCanvas(state.optiPathData[i], state.optiPathData[i + 1]);
          if (i === 0) ctx.moveTo(cx, cy);
          else ctx.lineTo(cx, cy);
        }
        ctx.strokeStyle = "#22f56e";
        ctx.lineWidth = 3.0;
        ctx.stroke();
      }

      // 4. Sub-Goal & Goal & Preview Arrows
      if (state.layers.goals) {
        if (state.nav.sub_goal) {
          this._drawArrow2D(ctx, state.nav.sub_goal.x, state.nav.sub_goal.y, state.nav.sub_goal.yaw, "#ec4899", "#ffffff", 8);
        }
        if (state.nav.goal) {
          this._drawArrow2D(ctx, state.nav.goal.x, state.nav.goal.y, state.nav.goal.yaw, "#f59e0b", "#ffffff", 11);
        }
      }
      if (state.goalPreview) {
        this._drawArrow2D(ctx, state.goalPreview.x, state.goalPreview.y, state.goalPreview.yaw, "#22c55e", "#ffffff", 13);
      }

      // 5. Robot Footprint (Polygon or Circle) & Arrow
      if (state.hasPose && state.layers.footprint && state.footprint) {
        const fp = state.footprint;
        const rx = state.robotPos[0];
        const ry = state.robotPos[1];
        const c = Math.cos(state.robotYaw);
        const s = Math.sin(state.robotYaw);
        const active = fp.enable !== false;
        const isCircle = (fp.shape === "circle") || !Array.isArray(fp.points) || fp.points.length < 3;

        ctx.save();
        if (isCircle) {
          const rad = Number(fp.radius) || 0;
          if (rad > 1e-4 && this.meta.resolution > 1e-6) {
            const [cx, cy] = this.worldToCanvas(rx, ry);
            const rPx = (rad / this.meta.resolution) * this.scale;
            ctx.beginPath();
            ctx.arc(cx, cy, rPx, 0, Math.PI * 2);
            ctx.fillStyle = active ? "rgba(34, 211, 238, 0.16)" : "rgba(148, 163, 184, 0.12)";
            ctx.fill();
            ctx.strokeStyle = active ? "#22d3ee" : "#94a3b8";
            ctx.lineWidth = 2.0;
            ctx.stroke();

            // Forward heading arc highlight
            ctx.beginPath();
            ctx.arc(cx, cy, rPx, -state.robotYaw - 0.52, -state.robotYaw + 0.52);
            ctx.strokeStyle = active ? "#4ade80" : "#f59e0b";
            ctx.lineWidth = 3.0;
            ctx.stroke();
          }
        } else {
          const pts = fp.points;
          const toCanvas = (lx, ly) => this.worldToCanvas(rx + c * lx - s * ly, ry + s * lx + c * ly);
          let maxX = -1e9;
          for (let i = 0; i < pts.length; i++) {
            const lx = Number(pts[i][0]) || 0;
            if (lx > maxX) maxX = lx;
          }
          ctx.beginPath();
          for (let i = 0; i < pts.length; i++) {
            const p = toCanvas(Number(pts[i][0]) || 0, Number(pts[i][1]) || 0);
            if (i === 0) ctx.moveTo(p[0], p[1]);
            else ctx.lineTo(p[0], p[1]);
          }
          ctx.closePath();
          ctx.fillStyle = active ? "rgba(34, 211, 238, 0.16)" : "rgba(148, 163, 184, 0.12)";
          ctx.fill();
          ctx.strokeStyle = active ? "#22d3ee" : "#94a3b8";
          ctx.lineWidth = 2.0;
          ctx.stroke();

          // Highlight front-most edge (+X)
          ctx.strokeStyle = active ? "#4ade80" : "#f59e0b";
          ctx.lineWidth = 3.0;
          for (let i = 0; i < pts.length; i++) {
            const a = pts[i];
            const b = pts[(i + 1) % pts.length];
            if ((Number(a[0]) || 0) >= maxX - 0.02 && (Number(b[0]) || 0) >= maxX - 0.02) {
              const p0 = toCanvas(Number(a[0]) || 0, Number(a[1]) || 0);
              const p1 = toCanvas(Number(b[0]) || 0, Number(b[1]) || 0);
              ctx.beginPath();
              ctx.moveTo(p0[0], p0[1]);
              ctx.lineTo(p1[0], p1[1]);
              ctx.stroke();
            }
          }
        }
        ctx.restore();
      }
      if (state.hasPose) {
        this._drawArrow2D(ctx, state.robotPos[0], state.robotPos[1], state.robotYaw, "#ef4444", "#ffffff", 11);
      }
    }

    _bindInteractions() {
      const c = this.canvas;
      let dragging = false;
      let goalDragging = false;
      let lastX = 0, lastY = 0;

      c.addEventListener("mousedown", (e) => {
        if (state.goalMode && e.button === 0) {
          const hit = this.clientToWorld(e.clientX, e.clientY);
          if (hit) {
            const gz = computeGoalHeight(hit[0], hit[1], hit[2]);
            goalDragging = true;
            state.goalPreview = { x: hit[0], y: hit[1], z: gz, yaw: state.robotYaw || 0 };
          }
          return;
        }
        dragging = true;
        lastX = e.clientX;
        lastY = e.clientY;
      });
      window.addEventListener("mousemove", (e) => {
        if (goalDragging && state.goalPreview) {
          const hit = this.clientToWorld(e.clientX, e.clientY);
          if (hit) {
            const dx = hit[0] - state.goalPreview.x;
            const dy = hit[1] - state.goalPreview.y;
            if (Math.hypot(dx, dy) > 0.12) {
              state.goalPreview.yaw = Math.atan2(dy, dx);
            }
          }
          return;
        }
        if (!dragging) return;
        const dpr = Math.min(window.devicePixelRatio || 1, 2);
        this.offsetX += (e.clientX - lastX) * dpr;
        this.offsetY += (e.clientY - lastY) * dpr;
        lastX = e.clientX;
        lastY = e.clientY;
      });
      window.addEventListener("mouseup", () => {
        if (goalDragging && state.goalPreview) {
          const g = state.goalPreview;
          goalDragging = false;
          state.goalPreview = null;
          submitInteractiveGoal(g.x, g.y, g.z, g.yaw);
          setGoalMode(false);
        }
        dragging = false;
      });

      c.addEventListener("wheel", (e) => {
        e.preventDefault();
        const rect = c.getBoundingClientRect();
        const dpr = Math.min(window.devicePixelRatio || 1, 2);
        const mx = (e.clientX - rect.left) * dpr;
        const my = (e.clientY - rect.top) * dpr;
        const factor = e.deltaY > 0 ? 0.88 : 1.14;
        this.offsetX = mx - (mx - this.offsetX) * factor;
        this.offsetY = my - (my - this.offsetY) * factor;
        this.scale = Math.max(0.1, Math.min(50, this.scale * factor));
      }, { passive: false });

      // Touch support
      let lastTouchDist = 0;
      let lastTapTime = 0;
      c.addEventListener("touchstart", (e) => {
        e.preventDefault();
        if (state.goalMode && e.touches.length === 1) {
          const hit = this.clientToWorld(e.touches[0].clientX, e.touches[0].clientY);
          if (hit) {
            const gz = computeGoalHeight(hit[0], hit[1], hit[2]);
            goalDragging = true;
            state.goalPreview = { x: hit[0], y: hit[1], z: gz, yaw: state.robotYaw || 0 };
          }
          return;
        }
        if (e.touches.length === 1) {
          const now = Date.now();
          if (now - lastTapTime < 280) {
            this.fitToView();
            lastTapTime = 0;
          } else {
            lastTapTime = now;
          }
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
        } else if (e.touches.length === 2) {
          goalDragging = false;
          state.goalPreview = null;
          lastTapTime = 0;
          const t0 = e.touches[0], t1 = e.touches[1];
          lastTouchDist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
          lastX = (t0.clientX + t1.clientX) / 2;
          lastY = (t0.clientY + t1.clientY) / 2;
        }
      }, { passive: false });

      c.addEventListener("touchmove", (e) => {
        e.preventDefault();
        if (goalDragging && state.goalPreview && e.touches.length === 1) {
          const hit = this.clientToWorld(e.touches[0].clientX, e.touches[0].clientY);
          if (hit) {
            const dx = hit[0] - state.goalPreview.x;
            const dy = hit[1] - state.goalPreview.y;
            if (Math.hypot(dx, dy) > 0.12) state.goalPreview.yaw = Math.atan2(dy, dx);
          }
          return;
        }
        const dpr = Math.min(window.devicePixelRatio || 1, 2);
        if (e.touches.length === 1) {
          const dx = e.touches[0].clientX - lastX;
          const dy = e.touches[0].clientY - lastY;
          if (Math.hypot(dx, dy) > 4) lastTapTime = 0;
          this.offsetX += dx * dpr;
          this.offsetY += dy * dpr;
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
        } else if (e.touches.length === 2) {
          const t0 = e.touches[0], t1 = e.touches[1];
          const dist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
          const cx = (t0.clientX + t1.clientX) / 2;
          const cy = (t0.clientY + t1.clientY) / 2;
          this.offsetX += (cx - lastX) * dpr;
          this.offsetY += (cy - lastY) * dpr;
          if (lastTouchDist > 0) {
            const rect = c.getBoundingClientRect();
            const mx = (cx - rect.left) * dpr;
            const my = (cy - rect.top) * dpr;
            const factor = dist / lastTouchDist;
            this.offsetX = mx - (mx - this.offsetX) * factor;
            this.offsetY = my - (my - this.offsetY) * factor;
            this.scale = Math.max(0.1, Math.min(50, this.scale * factor));
          }
          lastTouchDist = dist;
          lastX = cx;
          lastY = cy;
        }
      }, { passive: false });

      c.addEventListener("touchend", (e) => {
        if (goalDragging && state.goalPreview && e.touches.length === 0) {
          const g = state.goalPreview;
          goalDragging = false;
          state.goalPreview = null;
          submitInteractiveGoal(g.x, g.y, g.z, g.yaw);
          setGoalMode(false);
          return;
        }
        if (e.touches.length === 1) {
          lastX = e.touches[0].clientX;
          lastY = e.touches[0].clientY;
        }
        lastTouchDist = 0;
      });
    }
  }

  // =========================================================================
  // 6. Initialize Scenes, Navigation Tools & Top Bar UI
  // =========================================================================
  const scene3d = new NavScene3D(document.getElementById("canvas-3d"));
  const grid2d  = new GridMap2D(document.getElementById("canvas-grid2d"));

  function setGoalMode(enabled) {
    state.goalMode = Boolean(enabled);
    if (!state.goalMode) state.goalPreview = null;
    document.getElementById("btn-set-goal-mode").classList.toggle("goal-active", state.goalMode);
    document.getElementById("goal-mode-banner").classList.toggle("hidden", !state.goalMode);
    document.getElementById("canvas-3d").classList.toggle("goal-cursor", state.goalMode);
    document.getElementById("canvas-grid2d").classList.toggle("goal-cursor", state.goalMode);
    syncAltitudeDockVisibility();
  }

  function computeGoalHeight(wx, wy, fallbackZ) {
    if (state.goalZMode === "abs") {
      return state.goalZ;
    }
    const ez = getTerrainElevation(wx, wy);
    const baseZ = (ez !== null) ? ez : (Number.isFinite(fallbackZ) ? fallbackZ : 0.0);
    if (state.goalZMode === "agl") {
      return baseZ + state.goalZ;
    }
    return baseZ;
  }

  function submitGoalPose(x, y, z, yawRad, snapTerrain, zOffset = 0.0) {
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(yawRad)) {
      showToast("Invalid goal coordinates.", "error");
      return;
    }
    sendServerAction("set_goal", {
      x: Number(x.toFixed(4)),
      y: Number(y.toFixed(4)),
      z: Number((Number.isFinite(z) ? z : 0).toFixed(4)),
      yaw: Number(yawRad.toFixed(4)),
      snap_terrain: Boolean(snapTerrain),
      z_offset: Number((Number.isFinite(zOffset) ? zOffset : 0).toFixed(4)),
    });
  }

  function submitInteractiveGoal(x, y, z, yawRad) {
    if (state.goalZMode === "abs") {
      submitGoalPose(x, y, state.goalZ, yawRad, false, 0.0);
    } else if (state.goalZMode === "agl") {
      submitGoalPose(x, y, z, yawRad, true, state.goalZ);
    } else {
      submitGoalPose(x, y, z, yawRad, true, 0.0);
    }
  }

  function syncGoalAltitudeUi() {
    const zStr = state.goalZ.toFixed(1);
    const zSlider = document.getElementById("goal-z-slider");
    const popInput = document.getElementById("goal-input-z");
    if (zSlider) zSlider.value = zStr;
    if (popInput && document.activeElement !== popInput) popInput.value = zStr;

    const valBanner = document.getElementById("val-goal-z");
    const dockModeBtn = document.getElementById("btn-alt-dock-mode");
    if (valBanner) valBanner.textContent = (state.goalZMode === "agl" ? `+${zStr}m` : `${zStr}m`);
    if (dockModeBtn) {
      const labels = { terrain: "GND", agl: "AGL", abs: "ABS" };
      dockModeBtn.textContent = labels[state.goalZMode] || "ABS";
    }

    const modeSelect = document.getElementById("ctrl-goal-z-mode");
    if (modeSelect) modeSelect.value = state.goalZMode;
    document.querySelectorAll("#goal-z-mode-pill button").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.zmode === state.goalZMode);
    });
    const sliderWrap = document.getElementById("goal-alt-slider-wrap");
    if (sliderWrap) sliderWrap.classList.toggle("disabled", state.goalZMode === "terrain");
    syncAltitudeDockVisibility();
  }

  function syncAltitudeDockVisibility() {
    const dock = document.getElementById("alt-vertical-dock");
    if (!dock) return;
    const onMapTab = (state.activeTab === "nav3d" || state.activeTab === "grid");
    const visible = onMapTab && (state.goalMode || state.aerialMode);
    dock.classList.toggle("hidden", !visible);
    const ctrlPanel = document.getElementById("controls-panel");
    const ctrlOpen = (state.activeTab === "nav3d") && ctrlPanel && !ctrlPanel.classList.contains("hidden");
    dock.classList.toggle("shifted", Boolean(ctrlOpen));
  }

  function updateCurrentAltitudeIndicator() {
    const dot = document.getElementById("alt-dock-cur-dot");
    if (!dot) return;
    if (!state.hasPose) {
      dot.classList.add("hidden");
      return;
    }
    const zMin = 0.2, zMax = 5.0;
    const curZ = Number(state.robotPos[2]) || 0;
    const frac = clamp01((curZ - zMin) / (zMax - zMin));
    dot.style.top = `${((1.0 - frac) * 100).toFixed(1)}%`;
    dot.classList.remove("hidden");
  }

  function setGoalZ(val) {
    const clamped = Math.max(0.2, Math.min(5.0, Math.round(Number(val) * 10) / 10));
    if (!Number.isFinite(clamped)) return;
    state.goalZ = clamped;
    syncGoalAltitudeUi();
  }

  function setGoalZMode(mode, byUser = true) {
    if (mode !== "terrain" && mode !== "agl" && mode !== "abs") return;
    state.goalZMode = mode;
    if (byUser) state.goalZModeUserSet = true;
    const snapCb = document.getElementById("goal-snap-terrain");
    if (snapCb) snapCb.checked = (mode === "terrain");
    syncGoalAltitudeUi();
  }

  function applyGoalAltitudeHere() {
    if (!state.hasPose) {
      showToast("Waiting for robot pose (TF).", "error");
      return;
    }
    const rx = state.robotPos[0];
    const ry = state.robotPos[1];
    const rz = state.robotPos[2];
    const ryaw = state.robotYaw || 0;
    if (state.goalZMode === "terrain") {
      // Even if user kept "terrain" mode, "Set Z Here" explicitly commands the slider altitude
      submitGoalPose(rx, ry, state.goalZ, ryaw, false, 0.0);
    } else if (state.goalZMode === "agl") {
      const gz = computeGoalHeight(rx, ry, rz);
      submitGoalPose(rx, ry, gz, ryaw, true, state.goalZ);
    } else {
      submitGoalPose(rx, ry, state.goalZ, ryaw, false, 0.0);
    }
  }

  document.querySelectorAll("#goal-z-mode-pill button").forEach((btn) => {
    btn.addEventListener("click", () => setGoalZMode(btn.dataset.zmode, true));
  });
  document.getElementById("btn-alt-dock-mode").addEventListener("click", () => {
    const order = ["agl", "abs", "terrain"];
    const next = order[(order.indexOf(state.goalZMode) + 1) % order.length];
    setGoalZMode(next, true);
  });
  document.getElementById("ctrl-goal-z-mode").addEventListener("change", (e) => {
    setGoalZMode(e.target.value, true);
  });
  document.getElementById("goal-z-slider").addEventListener("input", (e) => {
    if (state.goalZMode === "terrain") setGoalZMode(state.aerialMode ? "agl" : "abs", true);
    setGoalZ(parseFloat(e.target.value));
  });
  document.getElementById("goal-input-z").addEventListener("input", (e) => {
    const v = parseFloat(e.target.value);
    if (Number.isFinite(v)) {
      state.goalZ = Math.max(0.2, Math.min(5.0, v));
      const zSlider = document.getElementById("goal-z-slider");
      const valBanner = document.getElementById("val-goal-z");
      if (zSlider) zSlider.value = state.goalZ.toFixed(1);
      if (valBanner) valBanner.textContent = (state.goalZMode === "agl" ? `+${state.goalZ.toFixed(1)}m` : `${state.goalZ.toFixed(1)}m`);
    }
  });
  document.querySelectorAll("#goal-z-presets button").forEach((btn) => {
    btn.addEventListener("click", () => {
      if (state.goalZMode === "terrain") setGoalZMode(state.aerialMode ? "agl" : "abs", true);
      setGoalZ(parseFloat(btn.dataset.z));
    });
  });
  document.getElementById("btn-goal-apply-z-here").addEventListener("click", applyGoalAltitudeHere);
  syncGoalAltitudeUi();

  function updatePlannerButtons(planner) {
    const p = (planner || "ilqr").toLowerCase();
    document.getElementById("btn-planner-ilqr").classList.toggle("active", p === "ilqr");
    document.getElementById("btn-planner-mppi").classList.toggle("active", p === "mppi");
  }

  // =========================================================================
  // 7.5 Emergency Stop, Twist Switcher & Modern Draggable Virtual Joystick
  // =========================================================================
  function updateJoySliderTrack(el, color) {
    if (!el) return;
    const min = parseFloat(el.min) || 0;
    const max = parseFloat(el.max) || 100;
    const val = parseFloat(el.value) || 0;
    const pct = Math.max(0, Math.min(100, ((val - min) / Math.max(1e-6, max - min)) * 100));
    el.style.background = `linear-gradient(90deg, ${color} 0%, ${color} ${pct}%, rgba(148, 163, 184, 0.2) ${pct}%, rgba(148, 163, 184, 0.2) 100%)`;
  }

  function updateJoyBarLabels(cmd = null) {
    const tw = state.twist;
    const j = state.joystick;
    const limLin = tw.max_vx * j.linScale;
    const limAng = tw.max_w * j.angScale;
    const fmt = (v) => (v >= 0 ? "+" : "") + v.toFixed(2);

    const linEl = document.getElementById("val-joy-lin");
    const angEl = document.getElementById("val-joy-ang");
    if (linEl) {
      linEl.textContent = (cmd && cmd.active)
        ? `${fmt(cmd.vx)} / ${limLin.toFixed(2)} m/s`
        : `${limLin.toFixed(2)} m/s`;
    }
    if (angEl) {
      angEl.textContent = (cmd && cmd.active)
        ? `${fmt(cmd.w)} / ${limAng.toFixed(2)} rad/s`
        : `${limAng.toFixed(2)} rad/s`;
    }
    updateJoySliderTrack(document.getElementById("joy-lin-scale"), "#38bdf8");
    updateJoySliderTrack(document.getElementById("joy-ang-scale"), "#f59e0b");
  }

  function updateTwistControlUi() {
    const tw = state.twist;
    const estopBtn = document.getElementById("btn-estop");
    const estopLbl = document.getElementById("label-estop");
    const estopSub = document.getElementById("label-estop-sub");
    const estopBanner = document.getElementById("estop-banner");

    estopBtn.classList.toggle("engaged", tw.ems);
    estopBtn.setAttribute("aria-pressed", tw.ems ? "true" : "false");
    estopLbl.textContent = tw.ems ? "解除" : "E-STOP";
    if (estopSub) estopSub.textContent = tw.ems ? "E-STOP ON" : "非常停止";
    estopBtn.title = tw.ems
      ? "クリックして非常停止を解除 (/twist_bridge/ems -> false)"
      : "非常停止を作動 (/twist_bridge/ems -> true)";
    estopBanner.classList.toggle("hidden", !tw.ems);

    const autoBtn = document.getElementById("btn-twist-auto");
    const manualBtn = document.getElementById("btn-twist-manual");
    autoBtn.classList.toggle("active", tw.mode !== "manual");
    manualBtn.classList.toggle("active", tw.mode === "manual");

    // Auto-show joystick when entering MANUAL mode, auto-hide when switching to AUTO
    if (tw.mode !== state.joystick.lastTwistMode) {
      state.joystick.lastTwistMode = tw.mode;
      if (tw.mode === "manual" && !state.joystick.open) {
        setJoystickOpen(true);
      } else if (tw.mode !== "manual" && state.joystick.open) {
        setJoystickOpen(false);
      }
    }

    // Inactive twist output conflict warning (MANUAL w/ /auto/cmd_vel active, or AUTO w/ /manual/cmd_vel active)
    const warnBanner = document.getElementById("twist-warn-banner");
    const warnText = document.getElementById("twist-warn-text");
    const warnActionBtn = document.getElementById("btn-twist-warn-action");
    const manualWithAutoCmd = (tw.mode === "manual") && Boolean(tw.auto_cmd_active);
    const autoWithManualCmd = (tw.mode !== "manual") && Boolean(tw.manual_cmd_active);

    autoBtn.classList.toggle("warn-pulse", manualWithAutoCmd);
    manualBtn.classList.toggle("warn-pulse", autoWithManualCmd);

    if (warnBanner && warnText && warnActionBtn) {
      if (manualWithAutoCmd) {
        warnText.textContent =
          `⚠ ${tw.auto_topic} 出力中 (現在 MANUAL) — AUTO 切替時の急発進に注意`;
        warnActionBtn.textContent = "Nav 停止 (Stop)";
        warnActionBtn.dataset.warnAction = "stop_nav";
        warnBanner.classList.toggle("below-estop", Boolean(tw.ems));
        warnBanner.classList.remove("hidden");
      } else if (autoWithManualCmd) {
        warnText.textContent =
          `⚠ ${tw.manual_topic} 出力中 (現在 AUTO) — MANUAL 切替時の急発進に注意`;
        warnActionBtn.textContent = "手動0送信 (Stop)";
        warnActionBtn.dataset.warnAction = "stop_manual";
        warnBanner.classList.toggle("below-estop", Boolean(tw.ems));
        warnBanner.classList.remove("hidden");
      } else {
        warnBanner.classList.add("hidden");
        warnBanner.classList.remove("below-estop");
      }
    }

    const joyPad = document.getElementById("joy-pad");
    joyPad.classList.toggle("disabled", tw.ems);

    // Holonomic & aerial sub-controls
    const drivePill = document.getElementById("joy-drive-pill");
    drivePill.classList.toggle("hidden", !tw.holonomic);
    if (!tw.holonomic && state.joystick.driveMode !== "turn") {
      state.joystick.driveMode = "turn";
    }
    const strafeMode = tw.holonomic && state.joystick.driveMode === "strafe";
    document.querySelectorAll("#joy-drive-pill button").forEach((b) => {
      b.classList.toggle("active", b.dataset.joyDrive === state.joystick.driveMode);
    });
    document.getElementById("joy-lbl-left").textContent = strafeMode ? "+Y" : "+W";
    document.getElementById("joy-lbl-right").textContent = strafeMode ? "-Y" : "-W";
    document.getElementById("joy-yaw-controls").classList.toggle("hidden", !strafeMode);
    document.getElementById("joy-vz-controls").classList.toggle("hidden", !state.aerialMode);
    updateJoyBarLabels(state.joystick.active ? computeJoystickTwist() : null);
  }

  function computeJoystickTwist() {
    const j = state.joystick;
    const tw = state.twist;
    if (tw.ems) return { vx: 0, vy: 0, vz: 0, w: 0, active: false };

    let nx = j.stickX; // right = +1, left = -1
    let ny = j.stickY; // up = +1, down = -1
    let yawIn = j.btnYaw;
    let vzIn = j.btnVz;

    // Keyboard overlay (when joystick panel is open)
    if (j.open && j.keys.size > 0) {
      let kx = 0, ky = 0;
      if (j.keys.has("w") || j.keys.has("arrowup"))    ky += 1;
      if (j.keys.has("s") || j.keys.has("arrowdown"))  ky -= 1;
      if (j.keys.has("d") || j.keys.has("arrowright")) kx += 1;
      if (j.keys.has("a") || j.keys.has("arrowleft"))  kx -= 1;
      if (j.keys.has("q")) yawIn += 1;
      if (j.keys.has("e")) yawIn -= 1;
      if (j.keys.has("r")) vzIn += 1;
      if (j.keys.has("f")) vzIn -= 1;
      if (kx !== 0 || ky !== 0) {
        const mag = Math.hypot(kx, ky);
        nx = mag > 1 ? kx / mag : kx;
        ny = mag > 1 ? ky / mag : ky;
      }
    }

    const mag = Math.hypot(nx, ny);
    const deadzone = 0.06;
    if (mag < deadzone) {
      nx = 0;
      ny = 0;
    } else {
      const scaled = Math.min(1, (mag - deadzone) / (1 - deadzone));
      nx = (nx / mag) * scaled;
      ny = (ny / mag) * scaled;
    }

    yawIn = Math.max(-1, Math.min(1, yawIn));
    vzIn = Math.max(-1, Math.min(1, vzIn));

    const strafeMode = tw.holonomic && j.driveMode === "strafe";
    const vx = ny * tw.max_vx * j.linScale;
    const vy = strafeMode ? (-nx * tw.max_vy * j.linScale) : 0;
    const w = strafeMode ? (yawIn * tw.max_w * j.angScale) : (Math.max(-1, Math.min(1, -nx + yawIn)) * tw.max_w * j.angScale);
    const vz = state.aerialMode ? (vzIn * tw.max_vz * j.linScale) : 0;
    const active = Math.abs(vx) > 1e-3 || Math.abs(vy) > 1e-3 || Math.abs(vz) > 1e-3 || Math.abs(w) > 1e-3;
    return { vx, vy, vz, w, active };
  }

  function renderJoystickVisual(cmd) {
    const j = state.joystick;
    const pad = document.getElementById("joy-pad");
    const knob = document.getElementById("joy-knob");
    const vec = document.getElementById("joy-vec");
    const maxR = (pad.clientWidth || 156) * 0.5 - 25;

    // Combine stick + keyboard for visual deflection
    let vxVis = j.stickX;
    let vyVis = j.stickY;
    if (vxVis === 0 && vyVis === 0 && j.open && j.keys.size > 0) {
      if (j.keys.has("w") || j.keys.has("arrowup"))    vyVis += 1;
      if (j.keys.has("s") || j.keys.has("arrowdown"))  vyVis -= 1;
      if (j.keys.has("d") || j.keys.has("arrowright")) vxVis += 1;
      if (j.keys.has("a") || j.keys.has("arrowleft"))  vxVis -= 1;
      const m = Math.hypot(vxVis, vyVis);
      if (m > 1) { vxVis /= m; vyVis /= m; }
    }

    const dx = vxVis * maxR;
    const dy = -vyVis * maxR;
    knob.style.transform = `translate(${dx.toFixed(1)}px, ${dy.toFixed(1)}px)`;

    const len = Math.hypot(dx, dy);
    const ang = Math.atan2(dy, dx);
    vec.style.width = `${len.toFixed(1)}px`;
    vec.style.transform = `translateY(-50%) rotate(${ang.toFixed(3)}rad)`;
    pad.classList.toggle("active", Boolean(cmd && cmd.active) || j.pointerId !== null);
    updateJoyBarLabels(cmd);
  }

  function applyJoystickPosition(left, top) {
    const overlay = document.getElementById("joystick-overlay");
    const wsEl = document.querySelector(".workspace");
    if (!overlay || !wsEl) return;
    const wsRect = wsEl.getBoundingClientRect();
    const w = overlay.offsetWidth || 222;
    const h = overlay.offsetHeight || 280;
    const clampedLeft = Math.max(8, Math.min(left, Math.max(8, wsRect.width - w - 8)));
    const clampedTop = Math.max(8, Math.min(top, Math.max(8, wsRect.height - h - 8)));
    overlay.style.left = `${Math.round(clampedLeft)}px`;
    overlay.style.top = `${Math.round(clampedTop)}px`;
    overlay.style.right = "auto";
    overlay.style.bottom = "auto";
    state.joystick.customPos = { left: Math.round(clampedLeft), top: Math.round(clampedTop) };
  }

  function restoreJoystickPosition() {
    if (state.joystick.customPos) {
      applyJoystickPosition(state.joystick.customPos.left, state.joystick.customPos.top);
      return;
    }
    try {
      const saved = JSON.parse(localStorage.getItem("mpc_nav_joystick_pos") || "null");
      if (saved && typeof saved.left === "number" && typeof saved.top === "number") {
        applyJoystickPosition(saved.left, saved.top);
      }
    } catch (_) {}
  }

  function sendJoystickTwist(forceStop = false) {
    const cmd = forceStop ? { vx: 0, vy: 0, vz: 0, w: 0, active: false } : computeJoystickTwist();
    renderJoystickVisual(cmd);
    sendServerAction("manual_twist", {
      vx: Number(cmd.vx.toFixed(4)),
      vy: Number(cmd.vy.toFixed(4)),
      vz: Number(cmd.vz.toFixed(4)),
      w: Number(cmd.w.toFixed(4)),
      stop: forceStop || !cmd.active,
    });
    state.joystick.active = cmd.active && !forceStop;
    return cmd.active && !forceStop;
  }

  function syncJoystickLoop() {
    const j = state.joystick;
    const cmd = computeJoystickTwist();
    renderJoystickVisual(cmd);

    if (cmd.active && !state.twist.ems) {
      sendJoystickTwist(false);
      if (!j.timer) {
        j.timer = setInterval(() => {
          if (!state.joystick.open || state.twist.ems) {
            stopJoystickNow();
            return;
          }
          const stillActive = sendJoystickTwist(false);
          if (!stillActive) {
            clearInterval(j.timer);
            j.timer = null;
          }
        }, 66); // ~15 Hz heartbeat while active
      }
    } else {
      if (j.timer) {
        clearInterval(j.timer);
        j.timer = null;
      }
      if (j.active) {
        sendJoystickTwist(true);
      }
    }
  }

  function stopJoystickNow(sendStopCmd = true) {
    const j = state.joystick;
    j.stickX = 0;
    j.stickY = 0;
    j.btnYaw = 0;
    j.btnVz = 0;
    j.keys.clear();
    j.pointerId = null;
    if (j.timer) {
      clearInterval(j.timer);
      j.timer = null;
    }
    document.querySelectorAll(".joy-hold-btn.active").forEach((b) => b.classList.remove("active"));
    renderJoystickVisual({ vx: 0, vy: 0, vz: 0, w: 0, active: false });
    if (sendStopCmd && (j.active || state.twist.mode === "manual")) {
      sendServerAction("manual_twist", { vx: 0, vy: 0, vz: 0, w: 0, stop: true });
    }
    j.active = false;
  }

  function setJoystickOpen(open) {
    state.joystick.open = Boolean(open);
    document.getElementById("joystick-overlay").classList.toggle("hidden", !state.joystick.open);
    if (state.joystick.open) {
      updateTwistControlUi();
      restoreJoystickPosition();
      renderJoystickVisual({ vx: 0, vy: 0, vz: 0, w: 0, active: false });
    } else {
      stopJoystickNow(true);
    }
  }

  function engageEmergencyStop(enable) {
    if (enable) {
      stopJoystickNow(true);
    }
    sendServerAction("emergency_stop", { enable: Boolean(enable) });
  }

  function switchTwistMode(mode) {
    if (mode === "manual") {
      setJoystickOpen(true);
    } else {
      setJoystickOpen(false);
    }
    sendServerAction("twist_switch", { source: mode });
  }

  // Bind E-STOP, Twist Switcher & Joystick UI events
  document.getElementById("btn-estop").addEventListener("click", () => {
    engageEmergencyStop(!state.twist.ems);
  });
  document.getElementById("btn-estop-release").addEventListener("click", () => {
    engageEmergencyStop(false);
  });
  document.getElementById("btn-twist-warn-action").addEventListener("click", (e) => {
    const act = e.currentTarget.dataset.warnAction;
    if (act === "stop_nav") {
      sendServerAction("stop_nav", {});
    } else if (act === "stop_manual") {
      stopJoystickNow(true);
    }
  });

  document.getElementById("btn-twist-auto").addEventListener("click", () => switchTwistMode("auto"));
  document.getElementById("btn-twist-manual").addEventListener("click", () => switchTwistMode("manual"));

  document.getElementById("btn-joystick-close").addEventListener("click", () => {
    setJoystickOpen(false);
  });

  document.querySelectorAll("#joy-drive-pill button").forEach((btn) => {
    btn.addEventListener("click", () => {
      state.joystick.driveMode = btn.dataset.joyDrive === "strafe" ? "strafe" : "turn";
      updateTwistControlUi();
      syncJoystickLoop();
    });
  });

  document.getElementById("joy-lin-scale").addEventListener("input", (e) => {
    const pct = Math.max(10, Math.min(100, parseInt(e.target.value, 10) || 100));
    state.joystick.linScale = pct / 100.0;
    syncJoystickLoop();
  });

  document.getElementById("joy-ang-scale").addEventListener("input", (e) => {
    const pct = Math.max(10, Math.min(100, parseInt(e.target.value, 10) || 100));
    state.joystick.angScale = pct / 100.0;
    syncJoystickLoop();
  });

  // Free-drag positioning of the Joystick card (mouse + touch)
  {
    const overlay = document.getElementById("joystick-overlay");
    let dragPtrId = null;
    let offsetX = 0;
    let offsetY = 0;

    overlay.addEventListener("pointerdown", (ev) => {
      // Allow dragging from drag bar or any empty card surface (ignore stick, sliders, buttons)
      if (ev.target.closest("#joy-pad, input, button")) return;
      ev.preventDefault();
      const wsRect = document.querySelector(".workspace").getBoundingClientRect();
      const rect = overlay.getBoundingClientRect();
      dragPtrId = ev.pointerId;
      offsetX = ev.clientX - rect.left;
      offsetY = ev.clientY - rect.top;
      applyJoystickPosition(rect.left - wsRect.left, rect.top - wsRect.top);
      overlay.classList.add("dragging");
      try { overlay.setPointerCapture(ev.pointerId); } catch (_) {}
    });

    overlay.addEventListener("pointermove", (ev) => {
      if (dragPtrId !== ev.pointerId) return;
      ev.preventDefault();
      const wsRect = document.querySelector(".workspace").getBoundingClientRect();
      applyJoystickPosition(ev.clientX - wsRect.left - offsetX, ev.clientY - wsRect.top - offsetY);
    });

    const endDrag = (ev) => {
      if (dragPtrId !== ev.pointerId) return;
      dragPtrId = null;
      overlay.classList.remove("dragging");
      try { overlay.releasePointerCapture(ev.pointerId); } catch (_) {}
      if (state.joystick.customPos) {
        try { localStorage.setItem("mpc_nav_joystick_pos", JSON.stringify(state.joystick.customPos)); } catch (_) {}
      }
    };
    overlay.addEventListener("pointerup", endDrag);
    overlay.addEventListener("pointercancel", endDrag);

    window.addEventListener("resize", () => {
      if (state.joystick.open && state.joystick.customPos) {
        applyJoystickPosition(state.joystick.customPos.left, state.joystick.customPos.top);
      }
    });
  }

  // Analog stick pointer tracking (Mouse + Touch)
  {
    const pad = document.getElementById("joy-pad");
    const updateStickFromEvent = (ev) => {
      const rect = pad.getBoundingClientRect();
      const cx = rect.left + rect.width * 0.5;
      const cy = rect.top + rect.height * 0.5;
      const maxR = Math.max(20, rect.width * 0.5 - 24);
      let dx = (ev.clientX - cx) / maxR;
      let dy = -(ev.clientY - cy) / maxR; // up is positive
      const mag = Math.hypot(dx, dy);
      if (mag > 1) {
        dx /= mag;
        dy /= mag;
      }
      state.joystick.stickX = dx;
      state.joystick.stickY = dy;
      syncJoystickLoop();
    };

    pad.addEventListener("pointerdown", (ev) => {
      if (state.twist.ems) {
        showToast("E-STOP 作動中のため手動操作できません。", "error");
        return;
      }
      ev.preventDefault();
      state.joystick.pointerId = ev.pointerId;
      try { pad.setPointerCapture(ev.pointerId); } catch (_) {}
      updateStickFromEvent(ev);
    });

    pad.addEventListener("pointermove", (ev) => {
      if (state.joystick.pointerId !== ev.pointerId) return;
      ev.preventDefault();
      updateStickFromEvent(ev);
    });

    const releaseStick = (ev) => {
      if (state.joystick.pointerId !== ev.pointerId) return;
      state.joystick.pointerId = null;
      state.joystick.stickX = 0;
      state.joystick.stickY = 0;
      try { pad.releasePointerCapture(ev.pointerId); } catch (_) {}
      syncJoystickLoop();
    };
    pad.addEventListener("pointerup", releaseStick);
    pad.addEventListener("pointercancel", releaseStick);
    pad.addEventListener("lostpointercapture", () => {
      if (state.joystick.pointerId !== null) {
        state.joystick.pointerId = null;
        state.joystick.stickX = 0;
        state.joystick.stickY = 0;
        syncJoystickLoop();
      }
    });
  }

  // Hold buttons for yaw (+W / -W) and drone altitude (+Z / -Z)
  function bindJoyHoldButton(btnId, field, value) {
    const btn = document.getElementById(btnId);
    if (!btn) return;
    let activePtr = null;
    const press = (ev) => {
      if (state.twist.ems) return;
      ev.preventDefault();
      activePtr = ev.pointerId;
      try { btn.setPointerCapture(ev.pointerId); } catch (_) {}
      btn.classList.add("active");
      state.joystick[field] = value;
      syncJoystickLoop();
    };
    const release = (ev) => {
      if (activePtr !== null && ev && ev.pointerId !== undefined && ev.pointerId !== activePtr) return;
      activePtr = null;
      btn.classList.remove("active");
      if (state.joystick[field] === value) {
        state.joystick[field] = 0;
        syncJoystickLoop();
      }
    };
    btn.addEventListener("pointerdown", press);
    btn.addEventListener("pointerup", release);
    btn.addEventListener("pointercancel", release);
    btn.addEventListener("lostpointercapture", () => release(null));
  }
  bindJoyHoldButton("btn-joy-yaw-left", "btnYaw", 1);
  bindJoyHoldButton("btn-joy-yaw-right", "btnYaw", -1);
  bindJoyHoldButton("btn-joy-vz-up", "btnVz", 1);
  bindJoyHoldButton("btn-joy-vz-down", "btnVz", -1);

  // Safety stop when window loses focus or tab becomes hidden
  window.addEventListener("blur", () => {
    if (state.joystick.active || state.joystick.keys.size > 0 || state.joystick.pointerId !== null) {
      stopJoystickNow(true);
    }
  });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden && (state.joystick.active || state.joystick.keys.size > 0)) {
      stopJoystickNow(true);
    }
  });

  document.getElementById("btn-set-goal-mode").addEventListener("click", () => {
    closeAllPopovers();
    setGoalMode(!state.goalMode);
  });

  document.getElementById("btn-goal-popover").addEventListener("click", (e) => {
    e.stopPropagation();
    setGoalMode(false);
    togglePopover("popover-goal", "btn-goal-popover");
  });

  document.getElementById("btn-goal-use-robot").addEventListener("click", () => {
    document.getElementById("goal-input-x").value = state.robotPos[0].toFixed(2);
    document.getElementById("goal-input-y").value = state.robotPos[1].toFixed(2);
    document.getElementById("goal-input-z").value = state.robotPos[2].toFixed(2);
    document.getElementById("goal-input-yaw").value = ((state.robotYaw * 180) / Math.PI).toFixed(1);
  });

  document.getElementById("btn-goal-send").addEventListener("click", () => {
    const x = parseFloat(document.getElementById("goal-input-x").value);
    const y = parseFloat(document.getElementById("goal-input-y").value);
    const z = parseFloat(document.getElementById("goal-input-z").value);
    const yawDeg = parseFloat(document.getElementById("goal-input-yaw").value) || 0;
    const snap = document.getElementById("goal-snap-terrain").checked;
    submitGoalPose(x, y, Number.isFinite(z) ? z : 0, (yawDeg * Math.PI) / 180.0, snap);
    closeAllPopovers();
  });

  document.querySelectorAll(".planner-pill button").forEach((btn) => {
    btn.addEventListener("click", () => {
      const target = btn.dataset.planner;
      if (!target) return;
      sendServerAction("switch_planner", { planner_type: target });
    });
  });

  function buildViewTabs() {
    const nav = document.getElementById("view-tabs");
    nav.innerHTML = "";
    for (const tab of VIEW_TABS) {
      const btn = document.createElement("button");
      btn.className = "view-tab" + (tab.id === state.activeTab ? " active" : "");
      btn.dataset.tabId = tab.id;
      btn.textContent = tab.label;
      btn.addEventListener("click", () => switchTab(tab.id));
      nav.appendChild(btn);
    }
  }

  function switchTab(tabId) {
    const tab = VIEW_TABS.find((t) => t.id === tabId);
    if (!tab) return;
    state.activeTab = tabId;

    document.querySelectorAll(".view-tab").forEach((el) => {
      el.classList.toggle("active", el.dataset.tabId === tabId);
    });
    document.querySelectorAll(".view-pane").forEach((el) => {
      el.classList.toggle("active", el.id === tab.pane);
    });
    if (tab.layout) {
      document.getElementById("viewport-grid").dataset.layout = tab.layout;
    }
    if (tab.id === "logs") {
      setGoalMode(false);
      document.getElementById("log-drawer").classList.remove("open");
      refreshClientButtons();
      renderLogsFull();
    } else if (tab.id === "manage") {
      setGoalMode(false);
      document.getElementById("log-drawer").classList.remove("open");
      refreshClientButtons();
      activateManageSubtab(state.system.manageSubtab);
    }
    syncHorizonOverlayVisibility();
    syncAltitudeDockVisibility();
    syncDataLogTimers();
    updatePoseLockUi();
    resizeAllCanvases();
  }

  function buildClientButtons() {
    const box = document.getElementById("client-actions");
    box.innerHTML = "";
    for (const def of CLIENT_TOP_BUTTONS) {
      const btn = document.createElement("button");
      btn.id = def.id;
      btn.className = "tab-action-btn" + (def.style ? " " + def.style : "");
      btn.textContent = def.label();
      btn.addEventListener("click", def.onClick);
      box.appendChild(btn);
    }
    refreshClientButtons();
  }

  function refreshClientButtons() {
    for (const def of CLIENT_TOP_BUTTONS) {
      const btn = document.getElementById(def.id);
      if (!btn) continue;
      btn.textContent = def.label();
      if (def.isActive) btn.classList.toggle("active", Boolean(def.isActive()));
    }
  }

  function buildServerActionButtons(actions) {
    state.serverActions = (actions || []).filter((a) => a.group !== "system");
    const box = document.getElementById("server-actions");
    box.innerHTML = "";
    for (const act of state.serverActions) {
      const btn = document.createElement("button");
      btn.className = "tab-action-btn" + (act.style && act.style !== "default" ? " " + act.style : "");
      btn.dataset.actionId = act.id;
      btn.textContent = act.label;
      btn.addEventListener("click", () => {
        btn.disabled = true;
        sendServerAction(act.id, {});
        setTimeout(() => { btn.disabled = false; }, 8000);
      });
      box.appendChild(btn);
    }
  }

  function setFollowMode(mode) {
    state.followMode = mode;
    document.getElementById("ctrl-follow").value = mode;
    refreshClientButtons();
  }

  function resizeAllCanvases() {
    scene3d.resize();
    grid2d.resize();
    renderHorizonChart();
    if (state.activeTab === "manage" && state.system.manageSubtab === "datalog") {
      renderDataLogPlot();
    }
  }

  window.addEventListener("resize", resizeAllCanvases);
  window.addEventListener("orientationchange", () => setTimeout(resizeAllCanvases, 150));
  if (window.visualViewport) {
    window.visualViewport.addEventListener("resize", () => requestAnimationFrame(resizeAllCanvases));
  }

  for (const el of document.querySelectorAll(".topbar, .action-strip, .tab-strip")) {
    el.addEventListener("wheel", (e) => {
      if (Math.abs(e.deltaY) > Math.abs(e.deltaX) && el.scrollWidth > el.clientWidth) {
        e.preventDefault();
        el.scrollLeft += e.deltaY;
      }
    }, { passive: false });
  }

  document.getElementById("hud-telemetry").addEventListener("click", () => {
    document.getElementById("hud-telemetry").classList.toggle("compact");
  });

  document.getElementById("btn-fab-zoom-in").addEventListener("click", () => scene3d._zoom(0.78));
  document.getElementById("btn-fab-zoom-out").addEventListener("click", () => scene3d._zoom(1.28));
  document.getElementById("btn-fab-recenter").addEventListener("click", () => scene3d.resetCamera(state.robotPos));

  // =========================================================================
  // 7. Control Panel & Log UI Bindings
  // =========================================================================
  document.getElementById("btn-close-controls").addEventListener("click", () => {
    document.getElementById("controls-panel").classList.add("hidden");
    refreshClientButtons();
    syncAltitudeDockVisibility();
  });

  document.getElementById("ctrl-follow").addEventListener("change", (e) => setFollowMode(e.target.value));
  document.getElementById("ctrl-camera").addEventListener("change", (e) => {
    state.cameraMode = e.target.value;
  });

  document.getElementById("ctrl-terrain-color").addEventListener("change", (e) => {
    state.terrainColorMode = e.target.value;
    scene3d.rebuildTerrainMesh();
    if (!state.hasOccupancyGrid && state.terrain) {
      updateTerrain2DFallback();
    }
  });

  document.getElementById("ctrl-terrain-alpha").addEventListener("input", (e) => {
    state.terrainAlpha = parseFloat(e.target.value);
    document.getElementById("val-terrain-alpha").textContent = state.terrainAlpha.toFixed(2);
  });

  document.getElementById("ctrl-sample-alpha").addEventListener("input", (e) => {
    state.sampleAlpha = parseFloat(e.target.value);
    document.getElementById("val-sample-alpha").textContent = state.sampleAlpha.toFixed(2);
  });

  document.getElementById("ctrl-point-size").addEventListener("input", (e) => {
    state.pointSize = parseFloat(e.target.value);
    document.getElementById("val-point-size").textContent = state.pointSize.toFixed(1);
  });

  function syncZRange() {
    const zMin = parseFloat(document.getElementById("ctrl-z-min").value);
    const zMax = parseFloat(document.getElementById("ctrl-z-max").value);
    if (Number.isFinite(zMin) && Number.isFinite(zMax) && zMax > zMin) {
      state.zMin = zMin;
      state.zMax = zMax;
      document.getElementById("val-z-range").textContent = `${zMin.toFixed(1)} ~ ${zMax.toFixed(1)}`;
      scene3d.rebuildTerrainMesh();
      if (!state.hasOccupancyGrid && state.terrain) {
        updateTerrain2DFallback();
      }
    }
  }
  document.getElementById("ctrl-z-min").addEventListener("change", syncZRange);
  document.getElementById("ctrl-z-max").addEventListener("change", syncZRange);

  const layerMap = [
    ["layer-terrain",     "terrain"],
    ["layer-samples",     "samples"],
    ["layer-opti",        "opti"],
    ["layer-global-path", "globalPath"],
    ["layer-goals",       "goals"],
    ["layer-footprint",   "footprint"],
    ["layer-cloud",       "cloud"],
    ["layer-grid2d",      "grid2d"],
    ["layer-floor",       "floor"],
    ["layer-axes",        "axes"],
  ];
  for (const [elId, key] of layerMap) {
    document.getElementById(elId).addEventListener("change", (e) => {
      state.layers[key] = e.target.checked;
    });
  }

  document.getElementById("layer-jsk").addEventListener("change", (e) => {
    document.getElementById("jsk-overlay").classList.toggle("hidden", !e.target.checked);
    syncHorizonOverlayVisibility();
  });

  function syncHorizonOverlayVisibility() {
    const onMapTab = (state.activeTab === "nav3d" || state.activeTab === "grid");
    const visible = state.showHorizon && onMapTab;
    const el = document.getElementById("horizon-overlay");
    const jskHidden = document.getElementById("jsk-overlay").classList.contains("hidden");
    el.classList.toggle("compact-top", state.activeTab === "nav3d" && jskHidden);
    el.classList.toggle("grid-top", state.activeTab === "grid");
    el.classList.toggle("hidden", !visible);

    const twistOverlay = document.getElementById("twist-mode-overlay");
    if (twistOverlay) {
      twistOverlay.classList.toggle("hidden", !onMapTab);
      twistOverlay.classList.toggle("grid-offset", state.activeTab === "grid");
    }
    if (visible) requestAnimationFrame(renderHorizonChart);
  }

  function setHorizonVisible(visible) {
    state.showHorizon = Boolean(visible);
    const cb = document.getElementById("layer-horizon");
    if (cb) cb.checked = state.showHorizon;
    refreshClientButtons();
    syncHorizonOverlayVisibility();
  }

  document.getElementById("layer-horizon").addEventListener("change", (e) => {
    setHorizonVisible(e.target.checked);
  });

  document.getElementById("btn-horizon-close").addEventListener("click", () => {
    setHorizonVisible(false);
  });

  function renderHorizonChart() {
    const overlay = document.getElementById("horizon-overlay");
    if (!overlay || overlay.classList.contains("hidden")) return;
    const canvas = document.getElementById("canvas-horizon");
    if (!canvas) return;

    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const cw = Math.max(120, Math.floor((canvas.clientWidth || 338) * dpr));
    const ch = Math.max(80, Math.floor((canvas.clientHeight || 168) * dpr));
    if (canvas.width !== cw || canvas.height !== ch) {
      canvas.width = cw;
      canvas.height = ch;
    }

    const ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, cw, ch);

    const h = state.horizon;
    const vxArr = Array.isArray(h.vx) ? h.vx : [];
    const vyArr = Array.isArray(h.vy) ? h.vy : [];
    const wArr = Array.isArray(h.w) ? h.w : [];
    const n = Math.min(vxArr.length, wArr.length);
    const dt = Number(h.dt) > 1e-4 ? Number(h.dt) : 0.1;
    const showVy = Boolean(h.holonomic) && vyArr.length >= n && vyArr.some((v) => Math.abs(v) > 1e-4);

    const vyLegend = document.getElementById("horizon-legend-vy");
    if (vyLegend) vyLegend.classList.toggle("hidden", !showVy);

    const metaEl = document.getElementById("horizon-meta");
    if (metaEl) {
      metaEl.textContent = (h.enabled && n > 0)
        ? `T=${n} · ${(n * dt).toFixed(1)}s`
        : "STANDBY";
    }

    const padL = 38 * dpr;
    const padR = 8 * dpr;
    const padT = 14 * dpr;
    const padB = 18 * dpr;
    const gapY = 14 * dpr;
    const plotW = Math.max(40, cw - padL - padR);
    const plotH = Math.max(24, (ch - padT - padB - gapY) * 0.5);

    const drawSubplot = (topY, label, unit, seriesList, minHalfRange, odomVal, showTimeTicks) => {
      const botY = topY + plotH;

      // Determine symmetric Y limit
      let maxAbs = minHalfRange;
      for (const s of seriesList) {
        for (let i = 0; i < s.data.length; i++) {
          const a = Math.abs(Number(s.data[i]) || 0);
          if (a > maxAbs) maxAbs = a;
        }
      }
      if (Number.isFinite(odomVal)) {
        maxAbs = Math.max(maxAbs, Math.abs(odomVal));
      }
      maxAbs = Math.ceil(maxAbs * 10) / 10;

      const valToY = (v) => {
        const clamped = Math.max(-maxAbs, Math.min(maxAbs, v));
        return topY + (0.5 - 0.45 * (clamped / maxAbs)) * plotH;
      };
      const zeroY = valToY(0);

      // Background frame
      ctx.fillStyle = "rgba(15, 23, 42, 0.35)";
      ctx.fillRect(padL, topY, plotW, plotH);

      // Horizontal gridlines (+max, 0, -max)
      ctx.strokeStyle = "rgba(148, 163, 184, 0.14)";
      ctx.lineWidth = 1;
      for (const frac of [0.05, 0.95]) {
        const gy = Math.round(topY + frac * plotH) + 0.5;
        ctx.beginPath();
        ctx.moveTo(padL, gy);
        ctx.lineTo(padL + plotW, gy);
        ctx.stroke();
      }
      // Zero line
      ctx.strokeStyle = "rgba(148, 163, 184, 0.36)";
      ctx.setLineDash([3 * dpr, 3 * dpr]);
      ctx.beginPath();
      ctx.moveTo(padL, Math.round(zeroY) + 0.5);
      ctx.lineTo(padL + plotW, Math.round(zeroY) + 0.5);
      ctx.stroke();
      ctx.setLineDash([]);

      // Y-axis tick labels
      ctx.fillStyle = "#8b98ad";
      ctx.font = `${9.5 * dpr}px ui-monospace, SFMono-Regular, Menlo, monospace`;
      ctx.textAlign = "right";
      ctx.textBaseline = "middle";
      ctx.fillText(`+${maxAbs.toFixed(1)}`, padL - 4 * dpr, topY + 0.08 * plotH);
      ctx.fillText("0.0", padL - 4 * dpr, zeroY);
      ctx.fillText(`-${maxAbs.toFixed(1)}`, padL - 4 * dpr, topY + 0.92 * plotH);

      // Title + live u[0] readout
      ctx.textAlign = "left";
      ctx.textBaseline = "bottom";
      ctx.fillStyle = "#cbd5e1";
      ctx.font = `600 ${9.5 * dpr}px ui-sans-serif, system-ui, sans-serif`;
      const primary = seriesList[0];
      const u0Txt = (primary.data.length > 0) ? ` u0=${Number(primary.data[0]).toFixed(2)} ${unit}` : "";
      ctx.fillText(`${label}${u0Txt}`, padL + 2 * dpr, topY - 2 * dpr);

      if (n >= 1 && h.enabled) {
        const denom = Math.max(1, n - 1);
        // Vertical time gridlines
        const totalSec = denom * dt;
        const stepSec = totalSec <= 2.0 ? 0.5 : (totalSec <= 5.0 ? 1.0 : 2.0);
        ctx.strokeStyle = "rgba(148, 163, 184, 0.12)";
        ctx.lineWidth = 1;
        for (let t = stepSec; t <= totalSec + 1e-4; t += stepSec) {
          const x = Math.round(padL + (t / Math.max(1e-4, totalSec)) * plotW) + 0.5;
          ctx.beginPath();
          ctx.moveTo(x, topY);
          ctx.lineTo(x, botY);
          ctx.stroke();
          if (showTimeTicks) {
            ctx.fillStyle = "#8b98ad";
            ctx.font = `${9 * dpr}px ui-monospace, SFMono-Regular, Menlo, monospace`;
            ctx.textAlign = "center";
            ctx.textBaseline = "top";
            ctx.fillText(`${t.toFixed(totalSec <= 2.0 ? 1 : 0)}s`, x, botY + 3 * dpr);
          }
        }
        if (showTimeTicks) {
          ctx.fillStyle = "#8b98ad";
          ctx.font = `${9 * dpr}px ui-monospace, SFMono-Regular, Menlo, monospace`;
          ctx.textAlign = "left";
          ctx.textBaseline = "top";
          ctx.fillText("0s", padL, botY + 3 * dpr);
        }

        // Plot series
        for (const s of seriesList) {
          if (s.data.length === 0) continue;
          ctx.beginPath();
          for (let i = 0; i < s.data.length; i++) {
            const x = padL + (i / denom) * plotW;
            const y = valToY(Number(s.data[i]) || 0);
            if (i === 0) ctx.moveTo(x, y);
            else ctx.lineTo(x, y);
          }
          ctx.strokeStyle = s.stroke;
          ctx.lineWidth = 1.9 * dpr;
          ctx.stroke();

          if (s.fill) {
            ctx.lineTo(padL + plotW, zeroY);
            ctx.lineTo(padL, zeroY);
            ctx.closePath();
            ctx.fillStyle = s.fill;
            ctx.fill();
          }

          // Highlight u[0] dot
          const y0 = valToY(Number(s.data[0]) || 0);
          ctx.beginPath();
          ctx.arc(padL, y0, 3 * dpr, 0, Math.PI * 2);
          ctx.fillStyle = s.stroke;
          ctx.fill();
        }
      } else {
        ctx.fillStyle = "rgba(148, 163, 184, 0.55)";
        ctx.font = `${10 * dpr}px ui-monospace, SFMono-Regular, Menlo, monospace`;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText("No active MPC horizon", padL + plotW * 0.5, topY + plotH * 0.5);
      }

      // Actual current odom velocity marker at t=0 (white ring)
      if (Number.isFinite(odomVal)) {
        const oy = valToY(odomVal);
        ctx.beginPath();
        ctx.arc(padL, oy, 3.2 * dpr, 0, Math.PI * 2);
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 1.4 * dpr;
        ctx.stroke();
      }
    };

    const linSeries = [{ data: vxArr, stroke: "#19d8cc", fill: "rgba(25, 216, 204, 0.14)" }];
    if (showVy) {
      linSeries.push({ data: vyArr, stroke: "#c084fc", fill: "rgba(192, 132, 252, 0.10)" });
    }
    drawSubplot(padT, "Linear", "m/s", linSeries, 0.4, Number(state.nav.vx), false);
    drawSubplot(padT + plotH + gapY, "Angular", "rad/s", [{ data: wArr, stroke: "#f59e0b", fill: "rgba(245, 158, 11, 0.14)" }], 1.2, Number(state.nav.w), true);
  }

  document.getElementById("jsk-overlay").addEventListener("click", (e) => {
    e.stopPropagation();
    togglePopover("popover-sysmon", "btn-sysmon-panel", () => {
      updateSysmonUi();
      requestAnimationFrame(renderSysmonChart);
    });
  });

  document.getElementById("btn-grid-fit").addEventListener("click", () => grid2d.fitToView());

  // Logs controls
  document.querySelectorAll("#log-filters-full .filter-chip").forEach((chip) => {
    chip.addEventListener("click", () => {
      state.logFilterLevel = chip.dataset.level;
      document.querySelectorAll("#log-filters-full .filter-chip").forEach((c) => c.classList.toggle("active", c === chip));
      renderLogsFull();
    });
  });

  document.getElementById("log-search").addEventListener("input", (e) => {
    state.logSearch = e.target.value.toLowerCase();
    renderLogsFull();
  });

  function clearLogs() {
    state.logs = [];
    document.getElementById("log-list-full").innerHTML = "";
    document.getElementById("log-list-drawer").innerHTML = "";
  }
  document.getElementById("btn-log-clear").addEventListener("click", clearLogs);
  document.getElementById("btn-drawer-clear").addEventListener("click", clearLogs);
  document.getElementById("btn-drawer-close").addEventListener("click", () => {
    document.getElementById("log-drawer").classList.remove("open");
    refreshClientButtons();
    resizeAllCanvases();
  });

  function formatLogElement(entry) {
    const div = document.createElement("div");
    div.className = "log-line " + (entry.level || "INFO");
    div.textContent = `[${entry.level}] [${entry.node}] ${entry.msg}`;
    return div;
  }

  function matchesLogFilter(entry) {
    if (state.logFilterLevel !== "ALL") {
      if (state.logFilterLevel === "ERROR") {
        if (entry.level !== "ERROR" && entry.level !== "FATAL") return false;
      } else if (entry.level !== state.logFilterLevel) {
        return false;
      }
    }
    if (state.logSearch) {
      const hay = `${entry.level} ${entry.node} ${entry.msg}`.toLowerCase();
      if (!hay.includes(state.logSearch)) return false;
    }
    return true;
  }

  function appendLog(entry) {
    state.logs.push(entry);
    if (state.logs.length > 1000) state.logs.shift();

    const fullBox = document.getElementById("log-list-full");
    if (matchesLogFilter(entry)) {
      fullBox.appendChild(formatLogElement(entry));
      if (fullBox.childElementCount > 1000) fullBox.removeChild(fullBox.firstChild);
      if (document.getElementById("log-autoscroll").checked) {
        fullBox.scrollTop = fullBox.scrollHeight;
      }
    }

    const drawerBox = document.getElementById("log-list-drawer");
    drawerBox.appendChild(formatLogElement(entry));
    if (drawerBox.childElementCount > 300) drawerBox.removeChild(drawerBox.firstChild);
    drawerBox.scrollTop = drawerBox.scrollHeight;
  }

  function renderLogsFull() {
    const fullBox = document.getElementById("log-list-full");
    fullBox.innerHTML = "";
    const frag = document.createDocumentFragment();
    for (const entry of state.logs) {
      if (matchesLogFilter(entry)) frag.appendChild(formatLogElement(entry));
    }
    fullBox.appendChild(frag);
    if (document.getElementById("log-autoscroll").checked) {
      fullBox.scrollTop = fullBox.scrollHeight;
    }
  }

  function showToast(message, kind = "info") {
    const container = document.getElementById("toast-container");
    const el = document.createElement("div");
    el.className = "toast " + kind;
    el.textContent = message;
    container.appendChild(el);
    setTimeout(() => {
      el.style.opacity = "0";
      el.style.transition = "opacity 0.3s";
      setTimeout(() => el.remove(), 300);
    }, 4500);
  }

  // =========================================================================
  // 8. WebSocket Binary + JSON Client with Auto-Reconnect
  // =========================================================================
  let ws = null;
  let reconnectTimer = null;

  function setConnStatus(status) {
    const dot = document.getElementById("conn-dot");
    const label = document.getElementById("conn-label");
    dot.className = "status-dot " + status;
    if (status === "connected") {
      label.textContent = `${location.host}`;
    } else if (status === "disconnected") {
      label.textContent = "Reconnecting...";
    } else {
      label.textContent = "Connecting...";
    }
  }

  function sendServerAction(id, payload = {}) {
    if (!ws || ws.readyState !== WebSocket.OPEN) {
      showToast("Not connected to server.", "error");
      return;
    }
    ws.send(JSON.stringify(Object.assign({ type: "action", id }, payload)));
  }

  function updateTerrain2DFallback() {
    const t = state.terrain;
    if (!t) return;
    const cellCount = t.width * t.height;
    const rgba = new Uint8Array(cellCount * 4);
    for (let i = 0; i < cellCount; i++) {
      const z = t.elev[i];
      const cn = t.cost[i] / 100.0;
      const o = i * 4;
      if (!Number.isFinite(z) && cn < 0.85) {
        rgba[o] = 28; rgba[o + 1] = 35; rgba[o + 2] = 48; rgba[o + 3] = 160;
      } else {
        const c = terrainCellColor(Number.isFinite(z) ? z : t.baseZ, cn, 1.0);
        rgba[o]     = Math.round(c[0] * 255);
        rgba[o + 1] = Math.round(c[1] * 255);
        rgba[o + 2] = Math.round(c[2] * 255);
        rgba[o + 3] = 240;
      }
    }
    const meta = {
      width: t.width,
      height: t.height,
      resolution: t.resolution,
      originX: t.originX,
      originY: t.originY,
      originZ: t.baseZ,
    };
    state.gridMeta = meta;
    scene3d.uploadGridTexture(meta, rgba);
    grid2d.updateMap(meta, rgba, "TerrainMap25D");
  }

  function handleBinaryFrame(buf) {
    if (buf.byteLength < 8) return;
    const view = new DataView(buf);
    const msgType = view.getUint8(0);

    if (msgType === BIN_TYPE.GRID_MAP) {
      if (buf.byteLength < 28) return;
      const width = view.getUint32(4, true);
      const height = view.getUint32(8, true);
      const resolution = view.getFloat32(12, true);
      const originX = view.getFloat32(16, true);
      const originY = view.getFloat32(20, true);
      const originZ = view.getFloat32(24, true);
      const cellCount = width * height;
      if (buf.byteLength < 28 + cellCount) return;

      const cells = new Int8Array(buf, 28, cellCount);
      const rgba = new Uint8Array(cellCount * 4);
      for (let i = 0; i < cellCount; i++) {
        const val = cells[i];
        let r = 80, g = 90, b = 105, a = 150;
        if (val === -1) {
          r = 45; g = 55; b = 70; a = 110;
        } else if (val === 0) {
          r = 220; g = 228; b = 235; a = 210;
        } else if (val >= 99) {
          r = 235; g = 55; b = 60; a = 255;
        } else {
          const u = val / 100.0;
          r = Math.round(220 + 25 * u);
          g = Math.round(220 - 150 * u);
          b = Math.round(220 - 180 * u);
          a = 235;
        }
        const o = i * 4;
        rgba[o] = r; rgba[o + 1] = g; rgba[o + 2] = b; rgba[o + 3] = a;
      }

      const meta = { width, height, resolution, originX, originY, originZ };
      state.hasOccupancyGrid = true;
      state.gridMeta = meta;
      scene3d.uploadGridTexture(meta, rgba);
      grid2d.updateMap(meta, rgba, "OccupancyGrid");
      return;
    }

    if (msgType === BIN_TYPE.TERRAIN_MAP) {
      if (buf.byteLength < 28) return;
      const width = view.getUint32(4, true);
      const height = view.getUint32(8, true);
      const resolution = view.getFloat32(12, true);
      const originX = view.getFloat32(16, true);
      const originY = view.getFloat32(20, true);
      const baseZ = view.getFloat32(24, true);
      const cellCount = width * height;
      const elevBytes = cellCount * 4;
      if (buf.byteLength < 28 + elevBytes + cellCount) return;

      const elev = new Float32Array(buf.slice(28, 28 + elevBytes));
      const cost = new Uint8Array(buf.slice(28 + elevBytes, 28 + elevBytes + cellCount));
      state.terrain = { width, height, resolution, originX, originY, baseZ, elev, cost };
      scene3d.rebuildTerrainMesh();
      if (!state.hasOccupancyGrid) {
        updateTerrain2DFallback();
      }
      return;
    }

    if (msgType === BIN_TYPE.MPPI_SAMPLES) {
      const vertexCount = view.getUint32(4, true);
      if (buf.byteLength < 8 + vertexCount * 28) return;
      const verts = new Float32Array(buf, 8, vertexCount * 7);
      state.sampleVerts = vertexCount > 0 ? new Float32Array(verts) : null;
      scene3d.uploadFloat32("samples", verts, vertexCount);
      return;
    }

    const count = view.getUint32(4, true);
    if (buf.byteLength < 8 + count * 12) return;
    const floats = new Float32Array(buf, 8, count * 3);

    switch (msgType) {
      case BIN_TYPE.POINT_CLOUD:
        state.counts.cloud = count;
        scene3d.uploadFloat32("cloud", floats, count);
        break;
      case BIN_TYPE.GLOBAL_PATH:
        state.counts.global_path = count;
        state.globalPathData = count > 0 ? new Float32Array(floats) : null;
        scene3d.uploadFloat32("globalPath", floats, count);
        break;
      case BIN_TYPE.OPTI_PATH:
        state.counts.opti_path = count;
        state.optiPathData = count > 0 ? new Float32Array(floats) : null;
        scene3d.uploadFloat32("optiPath", floats, count);
        break;
    }
  }

  function handleTextFrame(text) {
    let msg;
    try {
      msg = JSON.parse(text);
    } catch {
      return;
    }

    switch (msg.type) {
      case "actions":
        buildServerActionButtons(msg.actions);
        break;
      case "system_state":
        handleSystemState(msg);
        break;
      case "plugin_state":
        applyPluginsPayload(msg);
        break;
      case "plugins_config":
        handlePluginsConfig(msg);
        break;
      case "rosbag_list":
        handleRosbagList(msg);
        break;
      case "data_log_list":
        handleDataLogList(msg);
        break;
      case "data_log_stream":
        handleDataLogStream(msg);
        break;
      case "config_list":
        handleConfigList(msg);
        break;
      case "config_data":
        handleConfigData(msg);
        break;
      case "viewer_reset":
        clearViewerDisplay();
        break;
      case "pose":
        state.hasPose = Boolean(msg.has_pose);
        if (typeof msg.pose_ready === "boolean") {
          state.poseReady = msg.pose_ready;
        } else {
          state.poseReady = state.hasPose;
        }
        if (typeof msg.pose_reason === "string") {
          state.poseReason = msg.pose_reason;
        }
        updatePoseLockUi();
        state.tfSource = msg.source || "waiting...";
        if (typeof msg.aerial_mode === "boolean") {
          const prevAerial = state.aerialMode;
          state.aerialMode = msg.aerial_mode;
          if (state.aerialMode && !prevAerial && !state.goalZModeUserSet) {
            setGoalZMode("agl", false);
          }
          if (state.aerialMode !== prevAerial) {
            syncAltitudeDockVisibility();
          }
        }
        if (Array.isArray(msg.map_pose) && msg.map_pose.length === 16) {
          state.mapPose = new Float32Array(msg.map_pose);
          state.robotPos = [state.mapPose[12], state.mapPose[13], state.mapPose[14]];
          state.robotYaw = Math.atan2(state.mapPose[1], state.mapPose[0]);
        }
        if (msg.nav) {
          state.nav = msg.nav;
          updatePlannerButtons(msg.nav.planner);
        }
        if (msg.footprint) {
          const fp = msg.footprint;
          let pts = Array.isArray(fp.points) ? fp.points : [];
          if (pts.length < 3 && (typeof fp.front === "number" || typeof fp.rear === "number")) {
            const f = Number(fp.front) || 0.45, b = Number(fp.rear) || 0.45;
            const l = Number(fp.left) || 0.38, r = Number(fp.right) || 0.38;
            pts = [[f, l], [f, -r], [-b, -r], [-b, l]];
          }
          state.footprint = {
            enable: fp.enable !== false,
            shape: fp.shape === "circle" ? "circle" : "polygon",
            radius: Number(fp.radius) || 0.45,
            points: pts,
          };
        }
        if (msg.horizon) {
          state.horizon = msg.horizon;
          renderHorizonChart();
        }
        if (msg.twist) {
          const prevEms = state.twist.ems;
          state.twist = {
            source: msg.twist.source || "/auto/cmd_vel",
            mode: msg.twist.mode === "manual" ? "manual" : "auto",
            auto_topic: msg.twist.auto_topic || "/auto/cmd_vel",
            manual_topic: msg.twist.manual_topic || "/manual/cmd_vel",
            ems: Boolean(msg.twist.ems),
            ems_available: Boolean(msg.twist.ems_available),
            auto_cmd_active: Boolean(msg.twist.auto_cmd_active),
            auto_cmd: msg.twist.auto_cmd || { vx: 0, vy: 0, vz: 0, w: 0 },
            manual_cmd_active: Boolean(msg.twist.manual_cmd_active),
            manual_cmd: msg.twist.manual_cmd || { vx: 0, vy: 0, vz: 0, w: 0 },
            holonomic: Boolean(msg.twist.holonomic),
            max_vx: Number(msg.twist.max_vx) || 0.6,
            max_vy: Number(msg.twist.max_vy) || 0.4,
            max_vz: Number(msg.twist.max_vz) || 0.6,
            max_w: Number(msg.twist.max_w) || 1.2,
          };
          if (state.twist.ems && !prevEms) {
            stopJoystickNow(false);
          }
          updateTwistControlUi();
        }
        if (msg.counts) {
          state.counts = msg.counts;
        }
        if (typeof msg.clients === "number") {
          state.clients = msg.clients;
        }
        updateTelemetryHud();
        updateCurrentAltitudeIndicator();
        break;
      case "log":
        appendLog(msg);
        break;
      case "log_history":
        clearLogs();
        if (Array.isArray(msg.logs)) {
          for (const e of msg.logs) appendLog(e);
        }
        break;
      case "action_result": {
        const btn = document.querySelector(`[data-action-id="${msg.id}"]`);
        if (btn) btn.disabled = false;
        if (msg.id === "nav_start" || msg.id === "nav_stop") {
          updateNavLaunchUi();
        } else if (msg.id === "rosbag_start" || msg.id === "rosbag_stop") {
          updateRosbagUi();
        } else if (msg.id === "system_shutdown") {
          document.getElementById("btn-shutdown-confirm").disabled = false;
          if (msg.success) closeShutdownModal();
        } else if (msg.id === "rosbag_delete") {
          document.getElementById("btn-delbag-confirm").disabled = false;
          closeDeleteBagsModal();
        } else if (msg.id === "data_log_delete" || msg.id === "data_log_delete_file") {
          document.getElementById("btn-deldlog-confirm").disabled = false;
          closeDeleteDataLogsModal();
        } else if (msg.id === "config_save_params" || msg.id === "config_save_raw") {
          updateCfgSaveButtons();
        } else if (msg.id === "emergency_stop" && msg.success) {
          if (typeof msg.message === "string") {
            if (msg.message.includes("OFF")) state.twist.ems = false;
            else if (msg.message.includes("ON")) state.twist.ems = true;
            updateTwistControlUi();
            updateTelemetryHud();
          }
        }
        if ((msg.id === "refresh_topics" || msg.id === "rosbag_list" || msg.id === "data_log_list" || msg.id === "config_read" || msg.id === "manual_twist") && msg.success) {
          break;
        }
        if (msg.id === "config_list" && msg.success && !state.system.cfgMgr.showListToast) {
          break;
        }
        if (msg.id === "config_list") state.system.cfgMgr.showListToast = false;
        if (msg.id === "refresh_launch_files" && msg.success && !state.system.showLaunchToast) {
          break;
        }
        state.system.showLaunchToast = false;
        showToast(msg.message || (msg.success ? "Action succeeded" : "Action failed"), msg.success ? "success" : "error");
        break;
      }
    }
  }

  function clearViewerDisplay() {
    scene3d.clearAll();
    grid2d.clear();

    state.hasPose = false;
    state.mapPose = identityMat4();
    state.robotPos = [0, 0, 0];
    state.robotYaw = 0;
    state.tfSource = "waiting...";
    state.counts = { cloud: 0, global_path: 0, opti_path: 0, samples: 0 };
    state.globalPathData = null;
    state.optiPathData = null;
    state.sampleVerts = null;
    state.terrain = null;
    state.hasOccupancyGrid = false;
    state.gridMeta = null;
    state.nav.goal = null;
    state.nav.sub_goal = null;
    state.horizon = { enabled: false, holonomic: false, dt: 0.1, vx: [], vy: [], w: [] };

    scene3d.resetCamera([0, 0, 0]);
    clearLogs();
    updateTelemetryHud();
    renderHorizonChart();
  }

  // =========================================================================
  // 8.5 Navigation Launcher, Rosbag Recorder, System Monitor & Shutdown UI
  // =========================================================================
  function formatDuration(sec) {
    const s = Math.max(0, Math.floor(sec || 0));
    const mm = String(Math.floor(s / 60)).padStart(2, "0");
    const ss = String(s % 60).padStart(2, "0");
    return `${mm}:${ss}`;
  }

  function isHeavyTopic(name, type) {
    const n = (name || "").toLowerCase();
    const t = (type || "").toLowerCase();
    if (n.includes("sample_path") || n.includes("marker")) return true;
    if (n === "/rosout" || n === "/parameter_events" || n === "/web_viewer/registry") return true;
    if (t.includes("markerarray") || t.includes("occupancygrid")) return true;
    return false;
  }

  function togglePopover(popoverId, btnId, onOpen) {
    const pop = document.getElementById(popoverId);
    const willOpen = pop.classList.contains("hidden");
    closeAllPopovers();
    if (willOpen) {
      if (window.innerWidth <= 768) {
        document.getElementById("controls-panel").classList.add("hidden");
        refreshClientButtons();
      }
      pop.classList.remove("hidden");
      const btn = document.getElementById(btnId);
      if (btn) {
        btn.classList.add("active");
        if (btn.hasAttribute("aria-expanded")) btn.setAttribute("aria-expanded", "true");
      }
      if (onOpen) onOpen();
    }
  }

  function closeAllPopovers() {
    document.querySelectorAll(".top-popover").forEach((el) => el.classList.add("hidden"));
    document.getElementById("btn-goal-popover").classList.remove("active");
    document.getElementById("btn-nav-panel").classList.remove("active");
    document.getElementById("btn-rosbag-panel").classList.remove("active");
    document.getElementById("btn-sysmon-panel").classList.remove("active");
    const plugBtn = document.getElementById("btn-plugins-panel");
    if (plugBtn) {
      plugBtn.classList.remove("active");
      plugBtn.setAttribute("aria-expanded", "false");
    }
    const swBtn = document.getElementById("btn-viewer-switcher");
    if (swBtn) {
      swBtn.classList.remove("active");
      swBtn.setAttribute("aria-expanded", "false");
    }
  }

  // =========================================================================
  // 8.2 Viewer Switcher Dropdown (simple_slam <-> mpc_navigation)
  // =========================================================================
  const CURRENT_VIEWER_ID = "mpc_navigation";
  const DEFAULT_VIEWERS = [
    { id: "simple_slam",         label: "simple_slam",         description: "SLAM / Mapping",             defaultPort: 8080 },
    { id: "mpc_navigation",      label: "mpc_navigation",      description: "Navigation / MPC",           defaultPort: 8081 },
    { id: "simple_localization", label: "simple_localization", description: "Localization / Initial Pose", defaultPort: 8082 },
  ];

  function buildViewerUrl(port) {
    const proto = location.protocol === "https:" ? "https:" : "http:";
    const rawHost = location.hostname || "localhost";
    const host = rawHost.includes(":") && !rawHost.startsWith("[") ? `[${rawHost}]` : rawHost;
    return `${proto}//${host}:${port}/`;
  }

  function getViewerEntries() {
    const vw = state.system.viewers;
    const entries = [];
    const seen = new Set();

    const makeEntry = (id, defLabel, defDesc, defPort) => {
      const ros = vw.rosPeers.get(id);
      const probe = vw.probeState.get(id);
      const isCurrent = id === CURRENT_VIEWER_ID;
      const curPort = Number(location.port) || defPort;
      const port = isCurrent
        ? ((ros && ros.port) || curPort)
        : ((ros && ros.port) || (probe && probe.port) || defPort);
      let status = "offline";
      if (isCurrent || (ros && ros.online)) {
        status = "online";
      } else if (probe && probe.status) {
        status = probe.status;
      }
      return {
        id,
        label: (ros && ros.label) || defLabel || id,
        description: (ros && ros.description) || defDesc || "Web Viewer",
        port,
        current: isCurrent,
        status,
        rosConfirmed: Boolean(ros && ros.online),
        launchRunning: Boolean(ros && ros.launch_running),
        launchFile: (ros && ros.launch_file) || "",
      };
    };

    for (const def of DEFAULT_VIEWERS) {
      seen.add(def.id);
      entries.push(makeEntry(def.id, def.label, def.description, def.defaultPort));
    }
    for (const [id, ros] of vw.rosPeers.entries()) {
      if (seen.has(id)) continue;
      seen.add(id);
      entries.push(makeEntry(id, ros.label, ros.description, ros.port || 8080));
    }
    return entries;
  }

  async function probeViewerHealth(port, timeoutMs = 1000) {
    const ctrl = new AbortController();
    const timer = setTimeout(() => ctrl.abort(), timeoutMs);
    try {
      const res = await fetch(`${buildViewerUrl(port)}api/health`, {
        method: "GET",
        cache: "no-store",
        signal: ctrl.signal,
      });
      if (!res.ok) return { ok: false };
      let data = null;
      try { data = await res.json(); } catch (_) {}
      return { ok: true, data };
    } catch (_) {
      return { ok: false };
    } finally {
      clearTimeout(timer);
    }
  }

  function probePeerViewers() {
    const vw = state.system.viewers;
    const seq = ++vw.probeSeq;
    const entries = getViewerEntries();
    const targets = entries.filter((e) => !e.current && !e.rosConfirmed);
    if (targets.length === 0) {
      renderViewerSwitcher();
      return;
    }
    for (const t of targets) {
      vw.probeState.set(t.id, { status: "checking", port: t.port });
    }
    renderViewerSwitcher();

    for (const t of targets) {
      probeViewerHealth(t.port, 1000).then((res) => {
        if (vw.probeSeq !== seq) return;
        vw.probeState.set(t.id, {
          status: res.ok ? "online" : "offline",
          port: (res.ok && res.data && Number(res.data.port)) || t.port,
        });
        renderViewerSwitcher();
      });
    }
  }

  function positionViewerSwitcher() {
    const btn = document.getElementById("btn-viewer-switcher");
    const pop = document.getElementById("popover-viewer-switcher");
    if (!btn || !pop) return;
    const rect = btn.getBoundingClientRect();
    const popW = Math.min(276, window.innerWidth - 20);
    const left = Math.max(10, Math.min(rect.left, window.innerWidth - popW - 10));
    pop.style.left = `${Math.round(left)}px`;
  }

  function renderViewerSwitcher() {
    const listEl = document.getElementById("viewer-switcher-list");
    if (!listEl) return;
    const entries = getViewerEntries();
    listEl.innerHTML = "";

    for (const v of entries) {
      const url = buildViewerUrl(v.port);
      const isSlamRun = (v.id === "simple_slam") && (v.launchRunning || state.system.activeMode === "slam");
      const isLocRun = (v.id === "simple_localization") && (v.launchRunning || state.system.activeMode === "localization");
      const row = document.createElement("div");
      row.className = "viewer-item"
        + (v.current ? " current" : "")
        + (v.status === "offline" ? " offline" : "")
        + (isSlamRun ? " running-slam" : "")
        + (isLocRun ? " running-loc" : "");

      const mainBtn = document.createElement("button");
      mainBtn.type = "button";
      mainBtn.className = "viewer-item-main";
      mainBtn.setAttribute("role", "menuitem");

      const dot = document.createElement("span");
      dot.className = "mini-dot" + (v.status === "online" ? " running" : "");

      const info = document.createElement("div");
      info.className = "viewer-item-info";

      const head = document.createElement("div");
      head.className = "viewer-item-head";

      const name = document.createElement("span");
      name.className = "viewer-item-name";
      name.textContent = v.label;

      head.appendChild(name);

      if (isSlamRun) {
        const runBadge = document.createElement("span");
        runBadge.className = "viewer-badge running-slam";
        runBadge.textContent = "実行中";
        head.appendChild(runBadge);
      } else if (isLocRun) {
        const runBadge = document.createElement("span");
        runBadge.className = "viewer-badge running-loc";
        runBadge.textContent = "実行中";
        head.appendChild(runBadge);
      }

      const badge = document.createElement("span");
      if (v.current) {
        badge.className = "viewer-badge current";
        badge.textContent = "Current";
      } else if (v.status === "online") {
        badge.className = "viewer-badge online";
        badge.textContent = "Online";
      } else if (v.status === "checking") {
        badge.className = "viewer-badge";
        badge.textContent = "Checking...";
      } else {
        badge.className = "viewer-badge";
        badge.textContent = "Offline";
      }

      head.appendChild(badge);

      const meta = document.createElement("div");
      meta.className = "viewer-item-meta";
      meta.textContent = `${v.description} • :${v.port}` + ((isSlamRun || isLocRun) && v.launchFile ? ` • ${v.launchFile}` : "");

      info.appendChild(head);
      info.appendChild(meta);
      mainBtn.appendChild(dot);
      mainBtn.appendChild(info);

      mainBtn.addEventListener("click", async () => {
        if (v.current) {
          closeAllPopovers();
          return;
        }
        if (v.status === "online") {
          window.location.href = url;
          return;
        }
        const res = await probeViewerHealth(v.port, 900);
        if (res.ok) {
          window.location.href = url;
        } else {
          state.system.viewers.probeState.set(v.id, { status: "offline", port: v.port });
          renderViewerSwitcher();
          showToast(`${v.label} (:${v.port}) に接続できません。起動を確認するか、右の ↗ から開いてください。`, "error");
        }
      });

      row.appendChild(mainBtn);

      if (v.current) {
        const chk = document.createElement("span");
        chk.className = "viewer-item-check";
        chk.setAttribute("aria-hidden", "true");
        chk.textContent = "✓";
        row.appendChild(chk);
      } else {
        const ext = document.createElement("a");
        ext.className = "viewer-item-newtab";
        ext.href = url;
        ext.target = "_blank";
        ext.rel = "noopener noreferrer";
        ext.title = `Open ${v.label} in new tab`;
        ext.textContent = "↗";
        ext.addEventListener("click", (ev) => {
          ev.stopPropagation();
          closeAllPopovers();
        });
        row.appendChild(ext);
      }

      listEl.appendChild(row);
    }
  }

  function handleSystemState(msg) {
    if (!state.system.launchDirInitialized && typeof msg.launch_dir === "string") {
      const savedLaunchDir = localStorage.getItem("mpc_nav_launch_dir");
      const dirInput = document.getElementById("nav-launch-dir-input");
      if (savedLaunchDir) {
        dirInput.value = savedLaunchDir;
        sendServerAction("refresh_launch_files", { launch_dir: savedLaunchDir });
      } else {
        dirInput.value = msg.launch_dir || "";
      }
      state.system.launchDirInitialized = true;
    }

    const files = Array.isArray(msg.launch_files) ? msg.launch_files : [];
    const launchSig = files.map((f) => f.name).join("|");
    if (launchSig !== state.system.launchSig) {
      state.system.launchFiles = files;
      state.system.launchSig = launchSig;
      renderLaunchDropdown();
    }

    if (msg.nav) {
      state.system.nav = msg.nav;
    }
    updateNavLaunchUi();

    if (msg.rosbag) {
      state.system.rosbag = msg.rosbag;
      if (!state.system.dirInitialized) {
        const savedDir = localStorage.getItem("mpc_nav_rosbag_dir");
        const initDir = savedDir || msg.rosbag.default_dir || "~/rosbag";
        document.getElementById("bag-dir-input").value = initDir;
        document.getElementById("bagmgr-dir-input").value = initDir;
        state.system.bagMgr.dir = initDir;
        state.system.dirInitialized = true;
      }
    }

    if (msg.data_log) {
      const dm = state.system.dataLogMgr;
      const prevActive = dm.loggingActive;
      dm.loggingActive = Boolean(msg.data_log.active);
      if (typeof msg.data_log.logger_running === "boolean") dm.loggerRunning = msg.data_log.logger_running;
      if (msg.data_log.default_dir) dm.defaultDir = msg.data_log.default_dir;
      const tabDot = document.getElementById("dlog-tab-live-dot");
      if (tabDot) tabDot.classList.toggle("hidden", !dm.loggingActive);
      if (!dm.dirInitialized) {
        const savedDir = localStorage.getItem("mpc_nav_data_log_dir");
        const initDir = savedDir || msg.data_log.default_dir || msg.data_log.dir || "";
        const inp = document.getElementById("dlog-dir-input");
        if (inp) inp.value = initDir;
        dm.dir = initDir;
        dm.dirInitialized = true;
      }
      if (dm.loggingActive && !prevActive && state.activeTab === "manage" && state.system.manageSubtab === "datalog") {
        requestDataLogList();
      }
      if (state.activeTab === "manage" && state.system.manageSubtab === "datalog") {
        updateDataLogButtons();
      }
    }

    const topics = Array.isArray(msg.topics) ? msg.topics : [];
    const topicSig = topics.map((t) => `${t.name}:${t.type}`).join("|");
    if (topicSig !== state.system.topicSig) {
      state.system.topics = topics;
      state.system.topicSig = topicSig;
      for (const t of topics) {
        if (!state.system.knownTopics.has(t.name)) {
          state.system.knownTopics.add(t.name);
          if (!isHeavyTopic(t.name, t.type)) {
            state.system.selectedTopics.add(t.name);
          }
        }
      }
      renderTopicList();
    }
    updateRosbagUi();

    if (msg.metrics) {
      state.system.metrics = msg.metrics;
      state.system.cpuHistory.push(Number(msg.metrics.cpu) || 0);
      state.system.memHistory.push(Number(msg.metrics.mem_pct) || 0);
      if (state.system.cpuHistory.length > 60) state.system.cpuHistory.shift();
      if (state.system.memHistory.length > 60) state.system.memHistory.shift();
      updateSysmonUi();
    }

    if (msg.plugins || Array.isArray(msg.plugin_list)) {
      applyPluginsPayload(msg);
    }

    if (typeof msg.active_mode === "string") {
      state.system.activeMode = msg.active_mode;
      updateActiveModeBadge();
    }
    if (typeof msg.pose_ready === "boolean") {
      state.poseReady = msg.pose_ready;
    }
    if (typeof msg.pose_reason === "string") {
      state.poseReason = msg.pose_reason;
    }
    updatePoseLockUi();

    if (Array.isArray(msg.viewers)) {
      const map = new Map();
      for (const v of msg.viewers) {
        if (v && v.id) map.set(v.id, v);
      }
      state.system.viewers.rosPeers = map;
      const pop = document.getElementById("popover-viewer-switcher");
      if (pop && !pop.classList.contains("hidden")) {
        renderViewerSwitcher();
      }
    }
  }

  function renderLaunchDropdown() {
    const sel = document.getElementById("nav-launch-select");
    const prev = sel.value || localStorage.getItem("mpc_nav_launch_file") || "";
    sel.innerHTML = "";
    if (state.system.launchFiles.length === 0) {
      const opt = document.createElement("option");
      opt.value = "";
      opt.textContent = "(No launch files found)";
      sel.appendChild(opt);
      return;
    }
    let matchedPrev = false;
    for (const f of state.system.launchFiles) {
      const opt = document.createElement("option");
      opt.value = f.name;
      opt.textContent = f.name;
      if (f.name === prev) matchedPrev = true;
      sel.appendChild(opt);
    }
    if (matchedPrev) {
      sel.value = prev;
    } else {
      const preferred =
        state.system.launchFiles.find((f) => f.name === "mpc_3d.launch.py") ||
        state.system.launchFiles.find((f) => f.name === "mpc.launch.py");
      if (preferred) sel.value = preferred.name;
    }
  }

  function updateNavLaunchUi() {
    const nav = state.system.nav;
    const dotTop = document.getElementById("dot-nav");
    const dotBan = document.getElementById("dot-nav-banner");
    const lblTop = document.getElementById("label-nav-btn");
    const txtBan = document.getElementById("nav-launch-status-text");
    const btnStart = document.getElementById("btn-nav-start");
    const btnStop = document.getElementById("btn-nav-stop");
    const sel = document.getElementById("nav-launch-select");

    dotTop.className = "mini-dot" + (nav.running ? " running" : "");
    dotBan.className = "mini-dot" + (nav.running ? " running" : "");
    lblTop.textContent = nav.running ? `Nav (${formatDuration(nav.uptime_sec)})` : "Nav Launch";
    txtBan.textContent = nav.running ? `RUNNING: ${nav.launch_file} (${formatDuration(nav.uptime_sec)})` : "IDLE";

    btnStart.disabled = nav.running || state.system.launchFiles.length === 0;
    btnStop.disabled = !nav.running;
    sel.disabled = nav.running;
  }

  function renderTopicList() {
    const box = document.getElementById("bag-topic-list");
    const q = state.system.topicSearch;
    const topics = state.system.topics;
    box.innerHTML = "";

    let visibleCount = 0;
    const frag = document.createDocumentFragment();
    for (const t of topics) {
      if (q && !t.name.toLowerCase().includes(q) && !t.type.toLowerCase().includes(q)) continue;
      visibleCount++;
      const heavy = isHeavyTopic(t.name, t.type);
      const row = document.createElement("label");
      row.className = "topic-item";

      const cb = document.createElement("input");
      cb.type = "checkbox";
      cb.checked = state.system.selectedTopics.has(t.name);
      cb.disabled = state.system.rosbag.recording;
      cb.addEventListener("change", () => {
        if (cb.checked) state.system.selectedTopics.add(t.name);
        else state.system.selectedTopics.delete(t.name);
        updateTopicCountBadge();
      });

      const nameEl = document.createElement("span");
      nameEl.className = "topic-name";
      nameEl.textContent = t.name;
      nameEl.title = t.name;

      const typeEl = document.createElement("span");
      typeEl.className = "topic-type";
      typeEl.textContent = (t.type || "").split("/").pop() || "";
      typeEl.title = t.type || "";

      row.appendChild(cb);
      row.appendChild(nameEl);
      if (heavy) {
        const tag = document.createElement("span");
        tag.className = "topic-heavy-tag";
        tag.textContent = "heavy";
        row.appendChild(tag);
      }
      row.appendChild(typeEl);
      frag.appendChild(row);
    }

    if (visibleCount === 0) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent = topics.length === 0 ? "No active ROS 2 topics found." : "No topics match filter.";
      box.appendChild(empty);
    } else {
      box.appendChild(frag);
    }
    updateTopicCountBadge();
  }

  function updateTopicCountBadge() {
    const activeNames = new Set(state.system.topics.map((t) => t.name));
    let selectedActive = 0;
    for (const n of state.system.selectedTopics) {
      if (activeNames.has(n)) selectedActive++;
    }
    document.getElementById("bag-topic-count").textContent = `${selectedActive} / ${state.system.topics.length}`;
  }

  function updateRosbagUi() {
    const bag = state.system.rosbag;
    const dotTop = document.getElementById("dot-rosbag");
    const dotBan = document.getElementById("dot-bag-banner");
    const lblTop = document.getElementById("label-rosbag-btn");
    const txtBan = document.getElementById("bag-status-text");
    const btnStart = document.getElementById("btn-bag-start");
    const btnStop = document.getElementById("btn-bag-stop");
    const dirInput = document.getElementById("bag-dir-input");
    const nameInput = document.getElementById("bag-name-input");

    dotTop.className = "mini-dot" + (bag.recording ? " recording" : "");
    dotBan.className = "mini-dot" + (bag.recording ? " recording" : "");
    lblTop.textContent = bag.recording ? `REC ${formatDuration(bag.duration_sec)}` : "Rosbag";
    txtBan.textContent = bag.recording
      ? `RECORDING (${formatDuration(bag.duration_sec)}) -> ${bag.output_path}`
      : `IDLE (save to: ${dirInput.value || bag.default_dir || "~/rosbag"})`;

    btnStart.disabled = bag.recording;
    btnStop.disabled = !bag.recording;
    dirInput.disabled = bag.recording;
    nameInput.disabled = bag.recording;
    document.querySelectorAll("#bag-topic-list input[type='checkbox']").forEach((cb) => {
      cb.disabled = bag.recording;
    });
  }

  // JSK PieChart SVG Gauge Builder & Updater
  const JSK_ARC_RADIUS = 31;
  const JSK_ARC_CIRC = 2 * Math.PI * JSK_ARC_RADIUS;
  const JSK_GAUGES = [
    { key: "cpu",  label: "CPU"  },
    { key: "mem",  label: "MEM"  },
    { key: "temp", label: "TEMP" },
    { key: "disk", label: "DISK" },
  ];

  function initJskPieContainer(containerId) {
    const box = document.getElementById(containerId);
    if (!box) return;
    box.innerHTML = "";
    for (const g of JSK_GAUGES) {
      const wrap = document.createElement("div");
      wrap.className = "jsk-pie";
      wrap.dataset.gaugeKey = g.key;
      wrap.innerHTML = `
        <svg viewBox="0 0 100 116" aria-label="${g.label}">
          <circle class="jsk-pie-outer" cx="50" cy="48" r="42" />
          <circle class="jsk-pie-track" cx="50" cy="48" r="${JSK_ARC_RADIUS}" />
          <circle class="jsk-pie-arc" cx="50" cy="48" r="${JSK_ARC_RADIUS}"
            stroke-dasharray="${JSK_ARC_CIRC.toFixed(2)}"
            stroke-dashoffset="${JSK_ARC_CIRC.toFixed(2)}"
            transform="rotate(-90 50 48)" />
          <text class="jsk-pie-val" x="50" y="48">--</text>
          <text class="jsk-pie-label" x="50" y="108">${g.label}</text>
        </svg>
      `;
      box.appendChild(wrap);
    }
  }

  function updateJskPie(key, fraction, text, severity, visible = true) {
    const clamped = Math.min(1, Math.max(0, Number(fraction) || 0));
    const offset = JSK_ARC_CIRC * (1 - clamped);
    document.querySelectorAll(`.jsk-pie[data-gauge-key="${key}"]`).forEach((el) => {
      el.style.display = visible ? "" : "none";
      el.classList.remove("warn", "hot");
      if (severity === "warn") el.classList.add("warn");
      else if (severity === "hot") el.classList.add("hot");
      const arc = el.querySelector(".jsk-pie-arc");
      const val = el.querySelector(".jsk-pie-val");
      if (arc) arc.setAttribute("stroke-dashoffset", offset.toFixed(2));
      if (val) val.textContent = text;
    });
  }

  function updateSysmonUi() {
    const m = state.system.metrics;
    if (!m) return;

    const cpu = Number(m.cpu) || 0;
    const memPct = Number(m.mem_pct) || 0;
    const memUsedGb = (Number(m.mem_used_mb) || 0) / 1024;
    const memTotalGb = (Number(m.mem_total_mb) || 0) / 1024;
    const diskFreeGb = Number(m.disk_free_gb) || 0;
    const diskTotalGb = Number(m.disk_total_gb) || 0;
    const diskPct = Number(m.disk_pct) || 0;
    const hasTemp = Boolean(m.has_temp);
    const tempC = Number(m.temp_c) || 0;

    const dotTop = document.getElementById("dot-sysmon");
    const lblTop = document.getElementById("label-sysmon-btn");
    const cpuSev = cpu >= 90 ? "hot" : cpu >= 75 ? "warn" : "";
    const memSev = memPct >= 90 ? "hot" : memPct >= 80 ? "warn" : "";
    const tempSev = tempC >= 80 ? "hot" : tempC >= 70 ? "warn" : "";
    const diskSev = diskPct >= 92 ? "hot" : diskPct >= 82 ? "warn" : "";
    const sev = (cpuSev === "hot" || memSev === "hot" || (hasTemp && tempSev === "hot"))
      ? "hot"
      : (cpuSev === "warn" || memSev === "warn" || (hasTemp && tempSev === "warn")) ? "warn" : "running";
    dotTop.className = "mini-dot " + sev;
    lblTop.textContent = `CPU ${Math.round(cpu)}% · MEM ${Math.round(memPct)}%`;

    updateJskPie("cpu",  cpu / 100,    `${Math.round(cpu)}%`,    cpuSev,  true);
    updateJskPie("mem",  memPct / 100, `${Math.round(memPct)}%`, memSev,  true);
    updateJskPie("temp", tempC / 100,  `${Math.round(tempC)}°`,  tempSev, hasTemp);
    updateJskPie("disk", diskPct / 100,`${Math.round(diskPct)}%`,diskSev, true);

    const tempSuffix = hasTemp ? ` / ${tempC.toFixed(0)}°C` : "";
    document.getElementById("stat-sys").textContent = `CPU ${cpu.toFixed(0)}% / MEM ${memPct.toFixed(0)}%${tempSuffix}`;
    updateHudSummary();

    const cores = Array.isArray(m.cores) ? m.cores : [];
    document.getElementById("sysmon-cpu-val").textContent = `${cpu.toFixed(1)}% (${cores.length} cores)`;
    document.getElementById("sysmon-mem-val").textContent = `${memUsedGb.toFixed(1)} / ${memTotalGb.toFixed(1)} GB`;
    document.getElementById("sysmon-disk-val").textContent = `${diskFreeGb.toFixed(1)} / ${diskTotalGb.toFixed(1)} GB`;

    const tempRow = document.getElementById("sysmon-temp-row");
    if (hasTemp) {
      tempRow.style.display = "";
      const tempValEl = document.getElementById("sysmon-temp-val");
      tempValEl.textContent = `${tempC.toFixed(1)} °C`;
      tempValEl.style.color = tempC >= 80 ? "#f87171" : tempC >= 70 ? "#fbbf24" : "";
    } else {
      tempRow.style.display = "none";
    }

    if (Array.isArray(m.load) && m.load.length === 3) {
      document.getElementById("sysmon-load-val").textContent =
        `${Number(m.load[0]).toFixed(2)} / ${Number(m.load[1]).toFixed(2)} / ${Number(m.load[2]).toFixed(2)}`;
    }

    const coresBox = document.getElementById("sysmon-cores");
    if (cores.length > 0) {
      if (coresBox.childElementCount !== cores.length) {
        coresBox.innerHTML = "";
        for (let i = 0; i < cores.length; i++) {
          const cell = document.createElement("div");
          cell.className = "core-cell";
          cell.innerHTML = `<div class="core-head"><span>C${i}</span><span class="c-pct">0%</span></div><div class="core-bar"><div class="c-fill" style="width:0%"></div></div>`;
          coresBox.appendChild(cell);
        }
      }
      for (let i = 0; i < cores.length; i++) {
        const val = Math.min(100, Math.max(0, Number(cores[i]) || 0));
        const cell = coresBox.children[i];
        cell.querySelector(".c-pct").textContent = `${Math.round(val)}%`;
        const fill = cell.querySelector(".c-fill");
        fill.style.width = `${val}%`;
        fill.style.background = val >= 90 ? "#ef4444" : val >= 75 ? "#f59e0b" : "#19d8cc";
      }
    }

    if (!document.getElementById("popover-sysmon").classList.contains("hidden")) {
      renderSysmonChart();
    }
  }

  function renderSysmonChart() {
    const canvas = document.getElementById("canvas-sysmon");
    if (!canvas) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(100, Math.floor((canvas.clientWidth || 316) * dpr));
    const h = Math.max(60, Math.floor((canvas.clientHeight || 86) * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }

    const ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, w, h);

    ctx.strokeStyle = "rgba(139, 152, 173, 0.16)";
    ctx.lineWidth = 1;
    for (const frac of [0.25, 0.5, 0.75]) {
      const y = Math.round(h * frac) + 0.5;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }

    const drawSeries = (arr, strokeColor, fillColor) => {
      if (arr.length < 2) return;
      const maxPts = 60;
      const stepX = w / (maxPts - 1);
      const offset = maxPts - arr.length;

      ctx.beginPath();
      for (let i = 0; i < arr.length; i++) {
        const x = (offset + i) * stepX;
        const y = h - (Math.min(100, Math.max(0, arr[i])) / 100) * (h - 6 * dpr) - 3 * dpr;
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.strokeStyle = strokeColor;
      ctx.lineWidth = 1.8 * dpr;
      ctx.stroke();

      if (fillColor) {
        ctx.lineTo(w, h);
        ctx.lineTo(offset * stepX, h);
        ctx.closePath();
        ctx.fillStyle = fillColor;
        ctx.fill();
      }
    };

    drawSeries(state.system.memHistory, "#22c55e", "rgba(34, 197, 94, 0.10)");
    drawSeries(state.system.cpuHistory, "#19d8cc", "rgba(25, 216, 204, 0.16)");
  }

  function openShutdownModal() {
    closeAllPopovers();
    const lines = [];
    lines.push(`Navigation: ${state.system.nav.running ? "RUNNING (" + state.system.nav.launch_file + ")" : "IDLE"}`);
    lines.push(`Rosbag: ${state.system.rosbag.recording ? "RECORDING (" + formatDuration(state.system.rosbag.duration_sec) + ")" : "IDLE"}`);
    document.getElementById("shutdown-active-info").textContent = lines.join("\n");
    document.getElementById("shutdown-active-info").style.whiteSpace = "pre-line";
    document.getElementById("btn-shutdown-confirm").disabled = false;
    document.getElementById("modal-shutdown").classList.remove("hidden");
  }

  function closeShutdownModal() {
    document.getElementById("modal-shutdown").classList.add("hidden");
  }

  document.getElementById("btn-viewer-switcher").addEventListener("click", (e) => {
    e.stopPropagation();
    togglePopover("popover-viewer-switcher", "btn-viewer-switcher", () => {
      positionViewerSwitcher();
      renderViewerSwitcher();
      probePeerViewers();
    });
  });

  document.getElementById("btn-viewer-refresh").addEventListener("click", (e) => {
    e.stopPropagation();
    state.system.viewers.probeState.clear();
    probePeerViewers();
  });

  window.addEventListener("resize", () => {
    const pop = document.getElementById("popover-viewer-switcher");
    if (pop && !pop.classList.contains("hidden")) {
      positionViewerSwitcher();
    }
  });

  document.getElementById("btn-nav-panel").addEventListener("click", (e) => {
    e.stopPropagation();
    togglePopover("popover-nav", "btn-nav-panel", () => sendServerAction("refresh_launch_files"));
  });

  document.getElementById("btn-rosbag-panel").addEventListener("click", (e) => {
    e.stopPropagation();
    togglePopover("popover-rosbag", "btn-rosbag-panel", () => sendServerAction("refresh_topics"));
  });

  document.getElementById("btn-sysmon-panel").addEventListener("click", (e) => {
    e.stopPropagation();
    togglePopover("popover-sysmon", "btn-sysmon-panel", () => {
      updateSysmonUi();
      requestAnimationFrame(renderSysmonChart);
    });
  });

  document.querySelectorAll("[data-close-popover]").forEach((btn) => {
    btn.addEventListener("click", closeAllPopovers);
  });

  document.addEventListener("click", (e) => {
    if (!e.target.closest(".top-popover") && !e.target.closest("#system-actions") && !e.target.closest("#nav-quick-actions") && !e.target.closest("#btn-viewer-switcher")) {
      closeAllPopovers();
    }
  });

  document.addEventListener("keydown", (e) => {
    const tag = (document.activeElement && document.activeElement.tagName) || "";
    const inInput = tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT";
    if (e.key === "Escape") {
      setGoalMode(false);
      closeAllPopovers();
      closeShutdownModal();
      closeDeleteBagsModal();
      if (state.joystick.open) stopJoystickNow(true);
      return;
    }
    if (inInput || e.ctrlKey || e.metaKey || e.altKey) return;

    if (state.joystick.open) {
      const k = e.key.toLowerCase();
      if (k === " ") {
        e.preventDefault();
        stopJoystickNow(true);
        return;
      }
      if (["w", "a", "s", "d", "q", "e", "r", "f", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(k)) {
        e.preventDefault();
        if (!state.joystick.keys.has(k)) {
          state.joystick.keys.add(k);
          syncJoystickLoop();
        }
        return;
      }
    }

    if (e.key === "g" || e.key === "G") {
      if (state.activeTab === "nav3d" || state.activeTab === "grid") {
        if (!state.poseReady) {
          showToast("自己位置が確定していないためゴールを指定できません。", "error");
          return;
        }
        setGoalMode(!state.goalMode);
      }
    }
  });

  document.addEventListener("keyup", (e) => {
    if (!state.joystick.open || state.joystick.keys.size === 0) return;
    const k = e.key.toLowerCase();
    if (state.joystick.keys.delete(k)) {
      syncJoystickLoop();
    }
  });

  // Nav Launch actions
  document.getElementById("nav-launch-select").addEventListener("change", (e) => {
    localStorage.setItem("mpc_nav_launch_file", e.target.value);
  });

  function applyLaunchDir() {
    const dir = (document.getElementById("nav-launch-dir-input").value || "").trim();
    if (dir) localStorage.setItem("mpc_nav_launch_dir", dir);
    else localStorage.removeItem("mpc_nav_launch_dir");
    state.system.showLaunchToast = true;
    sendServerAction("refresh_launch_files", { launch_dir: dir });
  }

  document.getElementById("btn-apply-launch-dir").addEventListener("click", applyLaunchDir);
  document.getElementById("nav-launch-dir-input").addEventListener("keydown", (e) => {
    if (e.key === "Enter") applyLaunchDir();
  });
  document.getElementById("btn-refresh-launch").addEventListener("click", applyLaunchDir);

  document.getElementById("btn-nav-start").addEventListener("click", () => {
    const file = document.getElementById("nav-launch-select").value;
    if (!file) {
      showToast("Select a launch file first.", "error");
      return;
    }
    localStorage.setItem("mpc_nav_launch_file", file);
    document.getElementById("btn-nav-start").disabled = true;
    sendServerAction("nav_start", { launch_file: file });
  });

  document.getElementById("btn-nav-stop").addEventListener("click", () => {
    document.getElementById("btn-nav-stop").disabled = true;
    sendServerAction("nav_stop");
  });

  // Rosbag actions
  document.getElementById("bag-dir-input").addEventListener("input", (e) => {
    localStorage.setItem("mpc_nav_rosbag_dir", e.target.value);
    updateRosbagUi();
  });

  document.getElementById("bag-topic-search").addEventListener("input", (e) => {
    state.system.topicSearch = e.target.value.toLowerCase();
    renderTopicList();
  });

  document.getElementById("btn-topics-exclude-heavy").addEventListener("click", () => {
    state.system.selectedTopics.clear();
    for (const t of state.system.topics) {
      if (!isHeavyTopic(t.name, t.type)) state.system.selectedTopics.add(t.name);
    }
    renderTopicList();
  });

  document.getElementById("btn-topics-all").addEventListener("click", () => {
    state.system.selectedTopics.clear();
    for (const t of state.system.topics) state.system.selectedTopics.add(t.name);
    renderTopicList();
  });

  document.getElementById("btn-topics-none").addEventListener("click", () => {
    state.system.selectedTopics.clear();
    renderTopicList();
  });

  document.getElementById("btn-topics-refresh").addEventListener("click", () => {
    sendServerAction("refresh_topics");
  });

  document.getElementById("btn-bag-start").addEventListener("click", () => {
    const dir = (document.getElementById("bag-dir-input").value || "~/rosbag").trim();
    const bagName = (document.getElementById("bag-name-input").value || "").trim();
    const activeSet = new Set(state.system.topics.map((t) => t.name));
    const topics = Array.from(state.system.selectedTopics).filter((t) => activeSet.has(t));
    if (topics.length === 0) {
      showToast("記録するトピックを1つ以上選択してください。", "error");
      return;
    }
    localStorage.setItem("mpc_nav_rosbag_dir", dir);
    document.getElementById("btn-bag-start").disabled = true;
    sendServerAction("rosbag_start", { dir, bag_name: bagName, topics, record_all: false });
  });

  document.getElementById("btn-bag-stop").addEventListener("click", () => {
    document.getElementById("btn-bag-stop").disabled = true;
    sendServerAction("rosbag_stop");
  });

  // Shutdown Modal actions
  document.getElementById("btn-shutdown-open").addEventListener("click", openShutdownModal);
  document.getElementById("btn-shutdown-close").addEventListener("click", closeShutdownModal);
  document.getElementById("btn-shutdown-cancel").addEventListener("click", closeShutdownModal);
  document.getElementById("modal-shutdown").addEventListener("click", (e) => {
    if (e.target.id === "modal-shutdown") closeShutdownModal();
  });
  document.getElementById("btn-shutdown-confirm").addEventListener("click", () => {
    document.getElementById("btn-shutdown-confirm").disabled = true;
    sendServerAction("system_shutdown", { confirm: true });
  });

  // =========================================================================
  // 8.6 Rosbag Management Tab
  // =========================================================================
  function formatBytes(bytes) {
    const b = Math.max(0, Number(bytes) || 0);
    if (b >= 1024 * 1024 * 1024) return `${(b / (1024 * 1024 * 1024)).toFixed(2)} GB`;
    if (b >= 1024 * 1024) return `${(b / (1024 * 1024)).toFixed(1)} MB`;
    if (b >= 1024) return `${(b / 1024).toFixed(1)} KB`;
    return `${b} B`;
  }

  function requestRosbagList() {
    const dirInput = document.getElementById("bagmgr-dir-input");
    const dir = (dirInput.value || localStorage.getItem("mpc_nav_rosbag_dir") || "~/rosbag").trim();
    dirInput.value = dir;
    state.system.bagMgr.dir = dir;
    localStorage.setItem("mpc_nav_rosbag_dir", dir);
    sendServerAction("rosbag_list", { dir });
  }

  function handleRosbagList(msg) {
    const mgr = state.system.bagMgr;
    mgr.dir = msg.dir || mgr.dir;
    mgr.resolvedDir = msg.resolved_dir || mgr.dir;
    mgr.exists = Boolean(msg.exists);
    mgr.bags = Array.isArray(msg.bags) ? msg.bags : [];
    mgr.totalBytes = Number(msg.total_bytes) || 0;
    mgr.diskFreeGb = Number(msg.disk_free_gb) || 0;
    mgr.diskTotalGb = Number(msg.disk_total_gb) || 0;

    const validNames = new Set(mgr.bags.filter((b) => !b.is_recording).map((b) => b.name));
    for (const n of Array.from(mgr.selected)) {
      if (!validNames.has(n)) mgr.selected.delete(n);
    }
    renderRosbagList();
  }

  function updateBagMgrButtons() {
    const cnt = state.system.bagMgr.selected.size;
    const btn = document.getElementById("btn-bagmgr-delete-selected");
    btn.textContent = `Delete Selected (${cnt})`;
    btn.disabled = cnt === 0;
  }

  function renderRosbagList() {
    const mgr = state.system.bagMgr;
    const summaryEl = document.getElementById("bagmgr-summary");
    const listEl = document.getElementById("bagmgr-list");

    if (!mgr.exists) {
      summaryEl.textContent = `Directory not found: ${mgr.resolvedDir}`;
      listEl.innerHTML = `<div class="topic-empty">ディレクトリが存在しません: ${mgr.resolvedDir}</div>`;
      updateBagMgrButtons();
      return;
    }

    summaryEl.textContent =
      `${mgr.resolvedDir}  |  ${mgr.bags.length} bag(s) (${formatBytes(mgr.totalBytes)})  |  Free: ${mgr.diskFreeGb.toFixed(1)} / ${mgr.diskTotalGb.toFixed(1)} GB`;

    const q = mgr.search;
    listEl.innerHTML = "";
    const frag = document.createDocumentFragment();
    let visible = 0;

    for (const bag of mgr.bags) {
      if (q && !bag.name.toLowerCase().includes(q)) continue;
      visible++;

      const card = document.createElement("div");
      card.className = "bag-card" + (mgr.selected.has(bag.name) ? " selected" : "");

      const cb = document.createElement("input");
      cb.type = "checkbox";
      cb.checked = mgr.selected.has(bag.name);
      cb.disabled = bag.is_recording;
      cb.addEventListener("change", () => {
        if (cb.checked) mgr.selected.add(bag.name);
        else mgr.selected.delete(bag.name);
        card.classList.toggle("selected", cb.checked);
        updateBagMgrButtons();
      });

      const info = document.createElement("div");
      info.className = "bag-card-info";
      info.addEventListener("click", () => {
        if (bag.is_recording) return;
        cb.checked = !cb.checked;
        cb.dispatchEvent(new Event("change"));
      });

      const title = document.createElement("div");
      title.className = "bag-card-title";
      const nameSpan = document.createElement("span");
      nameSpan.className = "bag-name";
      nameSpan.textContent = bag.name;
      title.appendChild(nameSpan);

      if (bag.is_recording) {
        const recBadge = document.createElement("span");
        recBadge.className = "bag-badge rec";
        recBadge.textContent = "RECORDING";
        title.appendChild(recBadge);
      } else {
        const stBadge = document.createElement("span");
        stBadge.className = "bag-badge" + (bag.has_metadata ? "" : " incomplete");
        stBadge.textContent = bag.has_metadata ? (bag.storage || "bag") : "incomplete";
        title.appendChild(stBadge);
      }

      const meta = document.createElement("div");
      meta.className = "bag-meta";
      meta.innerHTML = `<span class="bag-size">${formatBytes(bag.size_bytes)}</span><span>${bag.file_count} files</span><span>${bag.modified || "-"}</span>`;

      info.appendChild(title);
      info.appendChild(meta);

      const delBtn = document.createElement("button");
      delBtn.className = "mini-btn danger";
      delBtn.textContent = "Delete";
      delBtn.disabled = bag.is_recording;
      delBtn.addEventListener("click", (e) => {
        e.stopPropagation();
        openDeleteBagsModal([bag.name]);
      });

      card.appendChild(cb);
      card.appendChild(info);
      card.appendChild(delBtn);
      frag.appendChild(card);
    }

    if (visible === 0) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent = mgr.bags.length === 0 ? "このディレクトリに rosbag はありません。" : "条件に一致する rosbag がありません。";
      listEl.appendChild(empty);
    } else {
      listEl.appendChild(frag);
    }
    updateBagMgrButtons();
  }

  function openDeleteBagsModal(names) {
    if (!names || names.length === 0) return;
    const mgr = state.system.bagMgr;
    mgr.pendingDeleteNames = names.slice();
    const byName = new Map(mgr.bags.map((b) => [b.name, b]));
    let totalBytes = 0;
    const lines = names.map((n) => {
      const b = byName.get(n);
      if (b) totalBytes += b.size_bytes;
      return `• ${n} (${b ? formatBytes(b.size_bytes) : "?"})`;
    });
    document.getElementById("delbag-warn-text").textContent =
      `${names.length} 件の rosbag（合計 ${formatBytes(totalBytes)}）を完全に削除しますか？`;
    document.getElementById("delbag-target-list").textContent = lines.join("\n");
    document.getElementById("btn-delbag-confirm").disabled = false;
    document.getElementById("modal-delete-bags").classList.remove("hidden");
  }

  function closeDeleteBagsModal() {
    document.getElementById("modal-delete-bags").classList.add("hidden");
    state.system.bagMgr.pendingDeleteNames = [];
  }

  document.getElementById("btn-bagmgr-refresh").addEventListener("click", requestRosbagList);
  document.getElementById("bagmgr-dir-input").addEventListener("keydown", (e) => {
    if (e.key === "Enter") requestRosbagList();
  });
  document.getElementById("bagmgr-search").addEventListener("input", (e) => {
    state.system.bagMgr.search = e.target.value.toLowerCase();
    renderRosbagList();
  });
  document.getElementById("btn-bagmgr-select-all").addEventListener("click", () => {
    const mgr = state.system.bagMgr;
    const q = mgr.search;
    for (const b of mgr.bags) {
      if (b.is_recording) continue;
      if (q && !b.name.toLowerCase().includes(q)) continue;
      mgr.selected.add(b.name);
    }
    renderRosbagList();
  });
  document.getElementById("btn-bagmgr-clear-sel").addEventListener("click", () => {
    state.system.bagMgr.selected.clear();
    renderRosbagList();
  });
  document.getElementById("btn-bagmgr-delete-selected").addEventListener("click", () => {
    openDeleteBagsModal(Array.from(state.system.bagMgr.selected));
  });

  document.getElementById("btn-delbag-close").addEventListener("click", closeDeleteBagsModal);
  document.getElementById("btn-delbag-cancel").addEventListener("click", closeDeleteBagsModal);
  document.getElementById("modal-delete-bags").addEventListener("click", (e) => {
    if (e.target.id === "modal-delete-bags") closeDeleteBagsModal();
  });
  document.getElementById("btn-delbag-confirm").addEventListener("click", () => {
    const names = state.system.bagMgr.pendingDeleteNames;
    if (!names || names.length === 0) return;
    document.getElementById("btn-delbag-confirm").disabled = true;
    sendServerAction("rosbag_delete", { dir: state.system.bagMgr.dir, names, confirm: true });
  });

  // =========================================================================
  // 8.7 Manage Sub-tabs & YAML Parameter Editor
  // =========================================================================
  function activateManageSubtab(subtab) {
    state.system.manageSubtab = subtab;
    document.querySelectorAll(".manage-subtab").forEach((el) => {
      el.classList.toggle("active", el.dataset.subtab === subtab);
    });
    document.getElementById("manage-panel-bags").classList.toggle("active", subtab === "bags");
    document.getElementById("manage-panel-datalog").classList.toggle("active", subtab === "datalog");
    document.getElementById("manage-panel-params").classList.toggle("active", subtab === "params");
    const plugPanel = document.getElementById("manage-panel-plugins");
    if (plugPanel) plugPanel.classList.toggle("active", subtab === "plugins");

    if (subtab === "bags") requestRosbagList();
    else if (subtab === "datalog") {
      requestDataLogList();
      requestAnimationFrame(() => renderDataLogPlot());
    } else if (subtab === "params") requestConfigList(false);
    else if (subtab === "plugins") sendServerAction("plugins_config_get", {});
    syncDataLogTimers();
  }

  // =========================================================================
  // 8.6.5 Data Logger Management & Interactive CSV Viewer / Plotter
  // =========================================================================
  const DLOG_PALETTE = [
    "#38bdf8", "#f59e0b", "#34d399", "#f472b6", "#a78bfa",
    "#fb7185", "#22d3ee", "#facc15", "#60a5fa", "#4ade80",
    "#fb923c", "#c084fc", "#2dd4bf", "#f87171",
  ];

  function getDlogSeriesColor(idx) {
    return DLOG_PALETTE[idx % DLOG_PALETTE.length];
  }

  function buildDataLogCsvUrl(session, file, download = false, offset = null) {
    const dm = state.system.dataLogMgr;
    const params = new URLSearchParams();
    if (dm.dir) params.set("dir", dm.dir);
    params.set("session", session);
    params.set("file", file);
    if (download) params.set("download", "1");
    if (offset !== null && offset !== undefined) params.set("offset", String(offset));
    return `/api/data_log/csv?${params.toString()}`;
  }

  function isDataLogPaneVisible() {
    return state.activeTab === "manage" && state.system.manageSubtab === "datalog";
  }

  function updateDataLogLiveUi() {
    const dm = state.system.dataLogMgr;
    const btn = document.getElementById("btn-dlog-live-toggle");
    if (btn) btn.classList.toggle("active", dm.liveMode);
    const winSel = document.getElementById("dlog-live-window");
    if (winSel) winSel.disabled = !dm.liveMode;
  }

  const DLOG_STREAM_SESSION = "__ros_live__";

  function setDataLogLiveMode(enabled) {
    const dm = state.system.dataLogMgr;
    dm.liveMode = Boolean(enabled);
    if (!dm.liveMode) {
      dm.liveWaiting = false;
      dm.liveRowsPerSec = 0;
    }
    updateDataLogLiveUi();
    syncDataLogTimers();
    updateDataLogMeta();
    renderDataLogPlot();
    if (dm.liveMode && dm.activeSession && dm.activeSession !== DLOG_STREAM_SESSION && dm.activeFile) {
      pollDataLogLiveOnce();
    }
  }

  function syncDataLogTimers() {
    const dm = state.system.dataLogMgr;
    const visible = isDataLogPaneVisible();

    if (visible && !dm.listPollTimer) {
      dm.listPollTimer = setInterval(() => {
        if (isDataLogPaneVisible() && ws && ws.readyState === WebSocket.OPEN) {
          requestDataLogList();
        }
      }, 2000);
    } else if (!visible && dm.listPollTimer) {
      clearInterval(dm.listPollTimer);
      dm.listPollTimer = null;
    }

    const isDiskLive = visible && dm.liveMode && Boolean(dm.activeSession && dm.activeSession !== DLOG_STREAM_SESSION && dm.activeFile);
    if (isDiskLive && !dm.liveTimer) {
      dm.liveTimer = setInterval(pollDataLogLiveOnce, 250);
      pollDataLogLiveOnce();
    } else if (!isDiskLive && dm.liveTimer) {
      clearInterval(dm.liveTimer);
      dm.liveTimer = null;
    }
  }

  function findLiveDataLogTarget() {
    const dm = state.system.dataLogMgr;
    // 1. Actively writing disk session
    for (const s of dm.sessions) {
      if (!s.is_live || !Array.isArray(s.files) || s.files.length === 0) continue;
      const liveFile = s.files.find((f) => f.is_live && f.name === "control_node.csv")
        || s.files.find((f) => f.is_live)
        || s.files[0];
      if (liveFile) return { session: s.name, file: liveFile.name, live: true };
    }
    // 2. Direct ROS /data_logger/log stream
    if (dm.rosStreams.size > 0) {
      const preferred = dm.rosStreams.has("control_node.csv")
        ? "control_node.csv"
        : Array.from(dm.rosStreams.keys())[0];
      return { session: DLOG_STREAM_SESSION, file: preferred, live: true };
    }
    // 3. Current data_logger_node session (even if paused between goals)
    for (const s of dm.sessions) {
      if (!s.is_current || !Array.isArray(s.files) || s.files.length === 0) continue;
      const f = s.files.find((x) => x.name === "control_node.csv") || s.files[0];
      if (f) return { session: s.name, file: f.name, live: true };
    }
    // 4. Newest non-empty session on disk
    const newest = dm.sessions.find((s) => !s.empty && Array.isArray(s.files) && s.files.length > 0);
    if (newest) {
      const f = newest.files.find((x) => x.name === "control_node.csv") || newest.files[0];
      if (f) return { session: newest.name, file: f.name, live: false };
    }
    return null;
  }

  function handleDataLogStream(msg) {
    const dm = state.system.dataLogMgr;
    if (!Array.isArray(msg.streams) || msg.streams.length === 0) return;

    const nowMs = performance.now();
    dm.loggingActive = true;
    const tabDot = document.getElementById("dlog-tab-live-dot");
    if (tabDot) tabDot.classList.remove("hidden");

    let newStreamAdded = false;
    let updatedActiveStream = false;

    for (const st of msg.streams) {
      if (!st || !st.file || !Array.isArray(st.rows) || st.rows.length === 0) continue;
      let entry = dm.rosStreams.get(st.file);
      if (!entry || (st.headers && entry.headers !== st.headers)) {
        const csv = parseCsvText((st.headers || "time_stamp") + "\n");
        entry = { headers: st.headers || "", csv, lastRxMs: nowMs, rateCount: 0, rateStartMs: nowMs, rowsPerSec: 0 };
        dm.rosStreams.set(st.file, entry);
        newStreamAdded = true;
      }

      const prevNumericLen = entry.csv.numericCols.length;
      const prevTotalPages = Math.max(1, Math.ceil(entry.csv.rowCount / dm.tablePageSize));
      const wasOnLastPage = dm.tablePage >= prevTotalPages - 1;
      const added = appendCsvChunk(entry.csv, st.rows.join("\n"));
      entry.lastRxMs = nowMs;
      entry.rateCount += added;
      if (nowMs - entry.rateStartMs >= 1000) {
        entry.rowsPerSec = Math.round((entry.rateCount * 1000) / Math.max(1, nowMs - entry.rateStartMs));
        entry.rateCount = 0;
        entry.rateStartMs = nowMs;
      }

      // Cap memory per ROS stream to 40,000 rows by trimming oldest 5,000 when exceeded
      if (entry.csv.rowCount > 40000) {
        const trim = 5000;
        entry.csv.rawRows.splice(0, trim);
        const keep = entry.csv.rowCount - trim;
        for (let c = 0; c < entry.csv.cols.length; c++) {
          entry.csv.cols[c].copyWithin(0, trim, entry.csv.rowCount);
        }
        entry.csv.rowCount = keep;
      }
      entry.csv.sizeBytes = entry.csv.rowCount * Math.max(16, entry.csv.headers.length * 10);

      if (dm.activeSession === DLOG_STREAM_SESSION && dm.activeFile === st.file && dm.liveMode) {
        dm.csv = entry.csv;
        dm.liveRowsPerSec = entry.rowsPerSec || Math.round((added * 1000) / 150);
        if (entry.csv.numericCols.length !== prevNumericLen) {
          if (dm.selectedCols.size === 0) dm.selectedCols = pickDefaultDataLogCols(entry.csv, dm.xCol);
          buildDataLogAxisAndChips();
        }
        updatedActiveStream = true;
        if (dm.viewMode !== "plot") {
          const newTotalPages = Math.max(1, Math.ceil(entry.csv.rowCount / dm.tablePageSize));
          if (wasOnLastPage) dm.tablePage = newTotalPages - 1;
        }
      }

      // If user is currently viewing the same CSV on disk with LIVE ON, trigger immediate disk tail!
      if (dm.liveMode && dm.activeSession && dm.activeSession !== DLOG_STREAM_SESSION && dm.activeFile === st.file) {
        pollDataLogLiveOnce();
      }
    }

    // If user clicked Open Live while waiting for first data, open the live ROS stream immediately!
    if (dm.liveWaiting && dm.rosStreams.size > 0 && isDataLogPaneVisible()) {
      dm.liveWaiting = false;
      const preferred = dm.rosStreams.has("control_node.csv") ? "control_node.csv" : Array.from(dm.rosStreams.keys())[0];
      openRosLiveStream(preferred);
      return;
    }

    if (isDataLogPaneVisible()) {
      if (newStreamAdded) {
        renderDataLogList();
      } else {
        updateDataLogButtons();
      }
      if (updatedActiveStream) {
        updateDataLogMeta();
        if (dm.viewMode !== "table") renderDataLogPlot();
        if (dm.viewMode !== "plot") renderDataLogTable();
      }
    }
  }

  function openRosLiveStream(file) {
    const dm = state.system.dataLogMgr;
    const entry = dm.rosStreams.get(file);
    if (!entry) return;

    dm.activeSession = DLOG_STREAM_SESSION;
    dm.activeFile = file;
    dm.liveMode = true;
    dm.liveWaiting = false;
    dm.csv = entry.csv;
    dm.zoomRange = null;
    dm.hoverIdx = -1;
    dm.tablePage = Math.max(0, Math.ceil(entry.csv.rowCount / dm.tablePageSize) - 1);

    const tsIdx = entry.csv.headers.indexOf("time_stamp");
    dm.xCol = tsIdx >= 0 ? tsIdx : (entry.csv.numericCols.length > 0 ? entry.csv.numericCols[0] : -1);
    dm.selectedCols = pickDefaultDataLogCols(entry.csv, dm.xCol);

    document.getElementById("dlog-empty-state").classList.add("hidden");
    document.getElementById("dlog-viewer-content").classList.remove("hidden");
    document.getElementById("dlog-active-title").textContent = `ROS LIVE (/data_logger/log) / ${file}`;
    const dlBtn = document.getElementById("btn-dlog-download-csv");
    dlBtn.classList.add("hidden");
    document.getElementById("btn-dlog-delete-active-csv").classList.add("hidden");
    document.getElementById("btn-dlog-delete-active-session").classList.add("hidden");

    updateDataLogLiveUi();
    syncDataLogTimers();
    updateDataLogMeta();
    buildDataLogAxisAndChips();
    applyDataLogViewMode(dm.viewMode);
    renderDataLogTable();
    renderDataLogList();
    requestAnimationFrame(() => renderDataLogPlot());
  }

  function requestDataLogList() {
    const dm = state.system.dataLogMgr;
    const dirInput = document.getElementById("dlog-dir-input");
    const raw = (dirInput.value || "").trim();
    const dir = raw || localStorage.getItem("mpc_nav_data_log_dir") || dm.defaultDir || "";
    if (dir) {
      dirInput.value = dir;
      dm.dir = dir;
      localStorage.setItem("mpc_nav_data_log_dir", dir);
      sendServerAction("data_log_list", { dir });
    } else {
      sendServerAction("data_log_list", {});
    }
  }

  function handleDataLogList(msg) {
    const dm = state.system.dataLogMgr;
    if (msg.dir) {
      dm.dir = msg.dir;
      const inp = document.getElementById("dlog-dir-input");
      if (inp && !inp.value) inp.value = msg.dir;
    }
    dm.resolvedDir = msg.resolved_dir || dm.dir;
    dm.exists = Boolean(msg.exists);
    if (typeof msg.logging_active === "boolean") dm.loggingActive = msg.logging_active;
    if (typeof msg.logger_running === "boolean") dm.loggerRunning = msg.logger_running;
    const tabDot = document.getElementById("dlog-tab-live-dot");
    if (tabDot) tabDot.classList.toggle("hidden", !dm.loggingActive);
    dm.sessions = Array.isArray(msg.sessions) ? msg.sessions : [];
    dm.totalBytes = Number(msg.total_bytes) || 0;
    dm.totalCsvs = Number(msg.total_csvs) || 0;
    dm.emptyCount = Number(msg.empty_count) || 0;
    dm.diskFreeGb = Number(msg.disk_free_gb) || 0;
    dm.diskTotalGb = Number(msg.disk_total_gb) || 0;

    const validSessions = new Set(dm.sessions.map((s) => s.name));
    for (const n of Array.from(dm.selected)) {
      if (!validSessions.has(n)) dm.selected.delete(n);
    }
    for (const n of Array.from(dm.expanded)) {
      if (!validSessions.has(n)) dm.expanded.delete(n);
    }

    // If active disk file was deleted, clear viewer
    if (dm.activeSession && dm.activeSession !== DLOG_STREAM_SESSION && dm.activeFile) {
      const sObj = dm.sessions.find((s) => s.name === dm.activeSession);
      const existsFile = sObj && Array.isArray(sObj.files) && sObj.files.some((f) => f.name === dm.activeFile);
      if (!existsFile) {
        clearDataLogViewer();
      }
    }

    // Auto-expand live/current session when it appears, or newest non-empty on first load
    const liveSess = dm.sessions.find((s) => (s.is_live || s.is_current) && !s.empty);
    if (liveSess && !dm.expanded.has(liveSess.name)) {
      dm.expanded.add(liveSess.name);
    } else if (dm.expanded.size === 0 && dm.sessions.length > 0) {
      const firstNonEmpty = dm.sessions.find((s) => !s.empty) || dm.sessions[0];
      if (firstNonEmpty) dm.expanded.add(firstNonEmpty.name);
    }

    // If waiting for first live CSV, or LIVE is on and a newer live session started with the same CSV
    if (dm.liveWaiting && liveSess && liveSess.files && liveSess.files.length > 0) {
      dm.liveWaiting = false;
      const targetFile = liveSess.files.find((f) => f.is_live && f.name === "control_node.csv")
        || liveSess.files.find((f) => f.is_live)
        || liveSess.files[0];
      loadDataLogCsv(liveSess.name, targetFile.name, false, true);
      return;
    }
    if (
      dm.liveMode &&
      dm.activeSession &&
      dm.activeSession !== DLOG_STREAM_SESSION &&
      liveSess &&
      liveSess.is_live &&
      liveSess.name !== dm.activeSession &&
      liveSess.files &&
      liveSess.files.some((f) => f.name === dm.activeFile)
    ) {
      loadDataLogCsv(liveSess.name, dm.activeFile, true, true);
      return;
    }

    renderDataLogList();
  }

  function updateDataLogButtons() {
    const dm = state.system.dataLogMgr;
    const cnt = dm.selected.size;
    const btn = document.getElementById("btn-dlog-delete-selected");
    btn.textContent = `Delete Selected Dirs (${cnt})`;
    btn.disabled = cnt === 0;
    const emptyBtn = document.getElementById("btn-dlog-select-empty");
    emptyBtn.textContent = dm.emptyCount > 0 ? `Select Empty (${dm.emptyCount})` : "Select Empty";
    emptyBtn.disabled = dm.emptyCount === 0;
    const delEmptyBtn = document.getElementById("btn-dlog-delete-empty");
    if (delEmptyBtn) {
      delEmptyBtn.textContent = dm.emptyCount > 0 ? `Delete Empty Dirs (${dm.emptyCount})` : "Delete Empty Dirs";
      delEmptyBtn.disabled = dm.emptyCount === 0;
    }
    const openLiveBtn = document.getElementById("btn-dlog-open-live");
    if (openLiveBtn) {
      const target = findLiveDataLogTarget();
      const canWait = dm.loggerRunning || dm.loggingActive;
      openLiveBtn.disabled = !target && !canWait;
      if (target && target.live) {
        openLiveBtn.textContent = "● Open Live";
        openLiveBtn.title = `Open live log: ${target.session === DLOG_STREAM_SESSION ? "ROS Stream" : target.session}/${target.file}`;
      } else if (canWait) {
        openLiveBtn.textContent = "● Watch Live";
        openLiveBtn.title = "Wait for incoming data_logger stream and open automatically";
      } else if (target) {
        openLiveBtn.textContent = "● Open Latest";
        openLiveBtn.title = `Open newest CSV in LIVE mode: ${target.session}/${target.file}`;
      } else {
        openLiveBtn.textContent = "● Open Live";
        openLiveBtn.title = "No logs available";
      }
    }
  }

  function renderDataLogList() {
    const dm = state.system.dataLogMgr;
    const summaryEl = document.getElementById("dlog-summary");
    const listEl = document.getElementById("dlog-session-list");
    const prevScrollTop = listEl.scrollTop;

    if (!dm.exists) {
      summaryEl.textContent = `Directory not found: ${dm.resolvedDir}`;
      listEl.innerHTML = `<div class="topic-empty">ディレクトリが存在しません: ${dm.resolvedDir}</div>`;
      updateDataLogButtons();
      return;
    }

    summaryEl.textContent =
      `${dm.resolvedDir}  |  ${dm.sessions.length} session(s) (${dm.totalCsvs} CSV, ${dm.emptyCount} empty, ${formatBytes(dm.totalBytes)})  |  Free: ${dm.diskFreeGb.toFixed(1)} / ${dm.diskTotalGb.toFixed(1)} GB`;

    const q = dm.search;
    listEl.innerHTML = "";
    const frag = document.createDocumentFragment();
    let visible = 0;

    // Pinned Direct ROS /data_logger/log Live Stream card (whenever messages have arrived)
    if (dm.rosStreams.size > 0) {
      const streamCard = document.createElement("div");
      streamCard.className =
        "dlog-session-card dlog-stream-card expanded" +
        (dm.activeSession === DLOG_STREAM_SESSION ? " active-session" : "");
      const sHead = document.createElement("div");
      sHead.className = "dlog-session-head";

      const sInfo = document.createElement("div");
      sInfo.className = "dlog-session-info";
      const sTitle = document.createElement("div");
      sTitle.className = "dlog-session-title";
      sTitle.innerHTML = `<span class="dlog-file-live-dot"></span><span class="dlog-session-name">ROS Live Stream</span><span class="bag-badge live">/data_logger/log</span>`;
      const sMeta = document.createElement("div");
      sMeta.className = "bag-meta";
      sMeta.textContent = `${dm.rosStreams.size} topic stream(s) • real-time WebSocket`;
      sInfo.appendChild(sTitle);
      sInfo.appendChild(sMeta);

      const clearStreamBtn = document.createElement("button");
      clearStreamBtn.className = "mini-btn";
      clearStreamBtn.textContent = "Clear";
      clearStreamBtn.title = "Clear in-memory live stream buffer";
      clearStreamBtn.addEventListener("click", (e) => {
        e.stopPropagation();
        dm.rosStreams.clear();
        if (dm.activeSession === DLOG_STREAM_SESSION) clearDataLogViewer();
        renderDataLogList();
      });

      sHead.appendChild(sInfo);
      sHead.appendChild(clearStreamBtn);
      streamCard.appendChild(sHead);

      const sFiles = document.createElement("div");
      sFiles.className = "dlog-files-list";
      for (const [fname, entry] of dm.rosStreams.entries()) {
        const row = document.createElement("div");
        row.className =
          "dlog-file-row" +
          (dm.activeSession === DLOG_STREAM_SESSION && dm.activeFile === fname ? " active" : "");
        row.addEventListener("click", () => openRosLiveStream(fname));

        const ldot = document.createElement("span");
        ldot.className = "dlog-file-live-dot";
        row.appendChild(ldot);

        const fnSpan = document.createElement("span");
        fnSpan.className = "dlog-file-name";
        fnSpan.textContent = fname;
        fnSpan.title = fname;
        row.appendChild(fnSpan);

        const cntSpan = document.createElement("span");
        cntSpan.className = "dlog-file-size";
        cntSpan.textContent = `${entry.csv.rowCount.toLocaleString()} rows`;
        row.appendChild(cntSpan);

        sFiles.appendChild(row);
      }
      streamCard.appendChild(sFiles);
      frag.appendChild(streamCard);
      visible++;
    }

    for (const sess of dm.sessions) {
      if (dm.hideEmpty && sess.empty) continue;
      const files = Array.isArray(sess.files) ? sess.files : [];
      if (q) {
        const matchSess = sess.name.toLowerCase().includes(q);
        const matchFile = files.some((f) => f.name.toLowerCase().includes(q));
        if (!matchSess && !matchFile) continue;
      }
      visible++;

      const isExpanded = dm.expanded.has(sess.name);
      const isActiveSess = dm.activeSession === sess.name;
      const card = document.createElement("div");
      card.className =
        "dlog-session-card" +
        (dm.selected.has(sess.name) ? " selected" : "") +
        (isExpanded ? " expanded" : "") +
        (isActiveSess ? " active-session" : "");

      const head = document.createElement("div");
      head.className = "dlog-session-head";

      const cb = document.createElement("input");
      cb.type = "checkbox";
      cb.checked = dm.selected.has(sess.name);
      cb.addEventListener("click", (e) => e.stopPropagation());
      cb.addEventListener("change", () => {
        if (cb.checked) dm.selected.add(sess.name);
        else dm.selected.delete(sess.name);
        card.classList.toggle("selected", cb.checked);
        updateDataLogButtons();
      });

      const caret = document.createElement("span");
      caret.className = "dlog-caret";
      caret.textContent = files.length > 0 ? "▸" : "•";

      const info = document.createElement("div");
      info.className = "dlog-session-info";

      const title = document.createElement("div");
      title.className = "dlog-session-title";
      const nameSpan = document.createElement("span");
      nameSpan.className = "dlog-session-name";
      nameSpan.textContent = sess.name;
      title.appendChild(nameSpan);

      if (sess.is_live) {
        const liveBadge = document.createElement("span");
        liveBadge.className = "bag-badge live";
        liveBadge.textContent = "LIVE";
        title.appendChild(liveBadge);
      } else if (sess.is_current) {
        const curBadge = document.createElement("span");
        curBadge.className = "bag-badge current";
        curBadge.textContent = "CURRENT";
        title.appendChild(curBadge);
      }

      const badge = document.createElement("span");
      badge.className = "bag-badge" + (sess.empty ? " incomplete" : "");
      if (sess.empty) {
        badge.textContent = "EMPTY DIR";
      } else if (files.length > 0 && sess.other_count > 0) {
        badge.textContent = `${files.length} CSV +${sess.other_count}`;
      } else if (files.length > 0) {
        badge.textContent = `${files.length} CSV`;
      } else {
        badge.textContent = `${sess.other_count || 0} files`;
      }
      title.appendChild(badge);

      const meta = document.createElement("div");
      meta.className = "bag-meta";
      meta.innerHTML = `<span class="bag-size">${formatBytes(sess.size_bytes)}</span><span>${sess.modified || "-"}</span>`;

      info.appendChild(title);
      info.appendChild(meta);

      const delBtn = document.createElement("button");
      delBtn.className = "mini-btn danger";
      delBtn.textContent = "Delete Dir";
      delBtn.title = "このセッションディレクトリごと削除";
      delBtn.addEventListener("click", (e) => {
        e.stopPropagation();
        openDeleteDataLogsModal({ mode: "sessions", names: [sess.name] });
      });

      head.addEventListener("click", () => {
        if (files.length === 0) {
          cb.checked = !cb.checked;
          cb.dispatchEvent(new Event("change"));
          return;
        }
        if (dm.expanded.has(sess.name)) {
          dm.expanded.delete(sess.name);
        } else {
          dm.expanded.add(sess.name);
          if (dm.activeSession !== sess.name) {
            loadDataLogCsv(sess.name, files[0].name);
          }
        }
        renderDataLogList();
      });

      head.appendChild(cb);
      head.appendChild(caret);
      head.appendChild(info);
      head.appendChild(delBtn);
      card.appendChild(head);

      if (files.length > 0) {
        const filesWrap = document.createElement("div");
        filesWrap.className = "dlog-files-list" + (isExpanded ? "" : " hidden");
        for (const f of files) {
          const row = document.createElement("div");
          row.className = "dlog-file-row" + (dm.activeSession === sess.name && dm.activeFile === f.name ? " active" : "");
          row.addEventListener("click", () => loadDataLogCsv(sess.name, f.name));

          if (f.is_live) {
            const ldot = document.createElement("span");
            ldot.className = "dlog-file-live-dot";
            ldot.title = "Currently recording";
            row.appendChild(ldot);
          }

          const fname = document.createElement("span");
          fname.className = "dlog-file-name";
          fname.title = f.name;
          fname.textContent = f.name;

          const fsize = document.createElement("span");
          fsize.className = "dlog-file-size";
          fsize.textContent = formatBytes(f.size_bytes);

          const dlA = document.createElement("a");
          dlA.className = "dlog-file-btn";
          dlA.href = buildDataLogCsvUrl(sess.name, f.name, true);
          dlA.download = `${sess.name}_${f.name}`;
          dlA.title = "Download CSV";
          dlA.textContent = "↓";
          dlA.addEventListener("click", (e) => e.stopPropagation());

          const fDel = document.createElement("button");
          fDel.type = "button";
          fDel.className = "dlog-file-btn danger";
          fDel.title = "Delete CSV file";
          fDel.textContent = "×";
          fDel.addEventListener("click", (e) => {
            e.stopPropagation();
            openDeleteDataLogsModal({ mode: "file", session: sess.name, file: f.name, sizeBytes: f.size_bytes });
          });

          row.appendChild(fname);
          row.appendChild(fsize);
          row.appendChild(dlA);
          row.appendChild(fDel);
          filesWrap.appendChild(row);
        }
        card.appendChild(filesWrap);
      }

      frag.appendChild(card);
    }

    if (visible === 0) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent =
        dm.sessions.length === 0 ? "このディレクトリに data_logger ログはありません。" : "条件に一致するセッションがありません。";
      listEl.appendChild(empty);
    } else {
      listEl.appendChild(frag);
    }
    listEl.scrollTop = prevScrollTop;
    updateDataLogButtons();
  }

  function clearDataLogViewer() {
    const dm = state.system.dataLogMgr;
    dm.activeSession = "";
    dm.activeFile = "";
    dm.csv = null;
    dm.byteOffset = 0;
    dm.liveMode = false;
    dm.zoomRange = null;
    dm.hoverIdx = -1;
    updateDataLogLiveUi();
    syncDataLogTimers();
    document.getElementById("dlog-empty-state").classList.remove("hidden");
    document.getElementById("dlog-viewer-content").classList.add("hidden");
  }

  function parseCsvText(text) {
    const lines = text.split(/\r?\n/);
    let headerIdx = -1;
    for (let i = 0; i < lines.length; i++) {
      if (lines[i].trim().length > 0) {
        headerIdx = i;
        break;
      }
    }
    if (headerIdx < 0) {
      return { headers: [], numericCols: [], cols: [], rawRows: [], rowCount: 0, capacity: 0 };
    }

    const headers = lines[headerIdx].split(",").map((s) => s.trim());
    const nCols = headers.length;
    const rawRows = [];
    for (let i = headerIdx + 1; i < lines.length; i++) {
      const ln = lines[i].trim();
      if (!ln) continue;
      rawRows.push(ln.split(","));
    }

    const rowCount = rawRows.length;
    const capacity = Math.max(rowCount, 1024);
    const cols = new Array(nCols);
    const numericCols = [];
    for (let c = 0; c < nCols; c++) {
      const arr = new Float64Array(capacity);
      let finiteCnt = 0;
      for (let r = 0; r < rowCount; r++) {
        const s = rawRows[r][c];
        if (s !== undefined && s !== "") {
          const v = Number(s);
          if (Number.isFinite(v)) {
            arr[r] = v;
            finiteCnt++;
          } else {
            arr[r] = NaN;
          }
        } else {
          arr[r] = NaN;
        }
      }
      cols[c] = arr;
      if (finiteCnt > 0) numericCols.push(c);
    }
    return { headers, numericCols, cols, rawRows, rowCount, capacity };
  }

  function appendCsvChunk(csv, chunkText) {
    if (!csv || !chunkText) return 0;
    const lines = chunkText.split(/\r?\n/);
    const newRows = [];
    for (let i = 0; i < lines.length; i++) {
      const ln = lines[i].trim();
      if (!ln) continue;
      newRows.push(ln.split(","));
    }
    if (newRows.length === 0) return 0;

    const nCols = csv.headers.length;
    const oldCount = csv.rowCount;
    const newCount = oldCount + newRows.length;
    if (newCount > csv.capacity) {
      const newCap = Math.max(csv.capacity * 2, newCount, 1024);
      for (let c = 0; c < nCols; c++) {
        const grown = new Float64Array(newCap);
        grown.set(csv.cols[c].subarray(0, oldCount));
        csv.cols[c] = grown;
      }
      csv.capacity = newCap;
    }

    const numericSet = new Set(csv.numericCols);
    let addedNumericCol = false;
    for (let i = 0; i < newRows.length; i++) {
      const row = newRows[i];
      csv.rawRows.push(row);
      const r = oldCount + i;
      for (let c = 0; c < nCols; c++) {
        const s = row[c];
        if (s !== undefined && s !== "") {
          const v = Number(s);
          if (Number.isFinite(v)) {
            csv.cols[c][r] = v;
            if (!numericSet.has(c)) {
              numericSet.add(c);
              addedNumericCol = true;
            }
          } else {
            csv.cols[c][r] = NaN;
          }
        } else {
          csv.cols[c][r] = NaN;
        }
      }
    }
    csv.rowCount = newCount;
    if (addedNumericCol) {
      csv.numericCols = Array.from(numericSet).sort((a, b) => a - b);
    }
    return newRows.length;
  }

  function updateDataLogMeta() {
    const dm = state.system.dataLogMgr;
    const csv = dm.csv;
    const el = document.getElementById("dlog-active-meta");
    if (!el || !csv) return;
    const metaParts = [
      `${csv.rowCount.toLocaleString()} rows`,
      `${csv.headers.length} cols`,
      formatBytes(csv.sizeBytes || 0),
    ];
    const tsIdx = csv.headers.indexOf("time_stamp");
    if (tsIdx >= 0 && csv.rowCount >= 2) {
      const t0 = csv.cols[tsIdx][0];
      const t1 = csv.cols[tsIdx][csv.rowCount - 1];
      if (Number.isFinite(t0) && Number.isFinite(t1)) {
        metaParts.push(`t: ${t0.toFixed(2)}s → ${t1.toFixed(2)}s (Δ${(t1 - t0).toFixed(2)}s)`);
      }
    }
    if (dm.liveMode) {
      if (dm.liveRowsPerSec > 0) {
        metaParts.push(`● LIVE (+${dm.liveRowsPerSec}/s)`);
      } else {
        metaParts.push("● LIVE (waiting for new rows)");
      }
    }
    el.textContent = metaParts.join("  •  ");
  }

  async function pollDataLogLiveOnce() {
    const dm = state.system.dataLogMgr;
    if (!dm.liveMode || dm.liveInFlight || dm.loading || !dm.activeSession || dm.activeSession === DLOG_STREAM_SESSION || !dm.activeFile || !dm.csv) return;
    if (!isDataLogPaneVisible()) return;

    const reqSession = dm.activeSession;
    const reqFile = dm.activeFile;
    const reqOffset = dm.byteOffset;
    dm.liveInFlight = true;
    try {
      const resp = await fetch(buildDataLogCsvUrl(reqSession, reqFile, false, reqOffset), { cache: "no-store" });
      if (!resp.ok) return;
      if (dm.activeSession !== reqSession || dm.activeFile !== reqFile || !dm.csv) return;

      if (resp.headers.get("X-Truncated") === "1") {
        dm.liveInFlight = false;
        loadDataLogCsv(reqSession, reqFile, true, true);
        return;
      }

      const newSizeHdr = resp.headers.get("X-File-Size");
      const text = await resp.text();
      if (dm.activeSession !== reqSession || dm.activeFile !== reqFile || !dm.csv) return;

      const nowMs = performance.now();
      const dtSec = dm.liveLastTickMs > 0 ? Math.max(0.1, (nowMs - dm.liveLastTickMs) / 1000) : 0.25;
      dm.liveLastTickMs = nowMs;

      // Fallback if server doesn't send X-File-Size (e.g., older binary or stripped headers)
      if (newSizeHdr === null) {
        const fullSize = new Blob([text]).size;
        if (fullSize !== dm.csv.sizeBytes && text.length > 0) {
          const prevRows = dm.csv.rowCount;
          const prevTotalPages = Math.max(1, Math.ceil(prevRows / dm.tablePageSize));
          const wasOnLastPage = dm.tablePage >= prevTotalPages - 1;
          const reparsed = parseCsvText(text);
          reparsed.sizeBytes = fullSize;
          dm.csv = reparsed;
          dm.byteOffset = fullSize;
          const added = Math.max(0, reparsed.rowCount - prevRows);
          dm.liveRowsPerSec = added > 0 ? Math.round(added / dtSec) : 0;
          if (dm.selectedCols.size === 0 && reparsed.numericCols.length > 0) {
            dm.selectedCols = pickDefaultDataLogCols(reparsed, dm.xCol);
            buildDataLogAxisAndChips();
          }
          updateDataLogMeta();
          if (dm.viewMode !== "table") renderDataLogPlot();
          if (dm.viewMode !== "plot") {
            const newTotalPages = Math.max(1, Math.ceil(dm.csv.rowCount / dm.tablePageSize));
            if (wasOnLastPage) dm.tablePage = newTotalPages - 1;
            renderDataLogTable();
          }
        } else {
          dm.liveRowsPerSec = 0;
          updateDataLogMeta();
        }
        return;
      }

      const parsedSz = Number(newSizeHdr);
      if (Number.isFinite(parsedSz) && parsedSz >= 0) {
        dm.byteOffset = parsedSz;
        dm.csv.sizeBytes = parsedSz;
      }

      if (text.length > 0) {
        const prevTotalPages = Math.max(1, Math.ceil(dm.csv.rowCount / dm.tablePageSize));
        const wasOnLastPage = dm.tablePage >= prevTotalPages - 1;
        const hadNoHeaders = dm.csv.headers.length === 0;
        if (hadNoHeaders) {
          dm.liveInFlight = false;
          loadDataLogCsv(reqSession, reqFile, true, true);
          return;
        }
        const prevNumericLen = dm.csv.numericCols.length;
        const added = appendCsvChunk(dm.csv, text);
        dm.liveRowsPerSec = added > 0 ? Math.round(added / dtSec) : 0;
        if (added > 0) {
          if (dm.csv.numericCols.length !== prevNumericLen) {
            if (dm.selectedCols.size === 0) {
              dm.selectedCols = pickDefaultDataLogCols(dm.csv, dm.xCol);
            }
            buildDataLogAxisAndChips();
          }
          updateDataLogMeta();
          if (dm.viewMode !== "table") renderDataLogPlot();
          if (dm.viewMode !== "plot") {
            const newTotalPages = Math.max(1, Math.ceil(dm.csv.rowCount / dm.tablePageSize));
            if (wasOnLastPage) dm.tablePage = newTotalPages - 1;
            renderDataLogTable();
          }
        }
      } else if (dm.liveRowsPerSec !== 0) {
        dm.liveRowsPerSec = 0;
        updateDataLogMeta();
      }
    } catch {
      // Transient network error while polling; retry next tick
    } finally {
      dm.liveInFlight = false;
    }
  }

  function pickDefaultDataLogCols(csv, xCol) {
    const sel = new Set();
    const preferred = ["vx", "u_vx", "w", "u_w", "target_dist", "vel", "angular"];
    for (const name of preferred) {
      const idx = csv.headers.indexOf(name);
      if (idx >= 0 && idx !== xCol && csv.numericCols.includes(idx)) {
        sel.add(idx);
        if (sel.size >= 4) break;
      }
    }
    if (sel.size === 0) {
      for (const idx of csv.numericCols) {
        if (idx === xCol) continue;
        sel.add(idx);
        if (sel.size >= 4) break;
      }
    }
    return sel;
  }

  async function loadDataLogCsv(session, file, preserveSelection = false, forceLive = null) {
    const dm = state.system.dataLogMgr;
    const sameFile = preserveSelection && dm.activeSession === session && dm.activeFile === file;
    const prevSelectedNames = sameFile && dm.csv ? Array.from(dm.selectedCols).map((i) => dm.csv.headers[i]) : null;
    const prevXName = sameFile && dm.csv && dm.xCol >= 0 ? dm.csv.headers[dm.xCol] : null;
    const prevXIdxMode = sameFile && dm.xCol === -1;

    dm.activeSession = session;
    dm.activeFile = file;
    dm.expanded.add(session);
    dm.loading = true;
    dm.liveWaiting = false;
    dm.liveRowsPerSec = 0;
    dm.byteOffset = 0;

    // Auto-enable LIVE mode when opening a live or current session's CSV (or respect explicit forceLive)
    if (forceLive !== null) {
      dm.liveMode = Boolean(forceLive);
    } else if (!sameFile) {
      const sessObj = dm.sessions.find((s) => s.name === session);
      const fileObj = sessObj && Array.isArray(sessObj.files) ? sessObj.files.find((f) => f.name === file) : null;
      dm.liveMode = Boolean((fileObj && fileObj.is_live) || (sessObj && (sessObj.is_live || sessObj.is_current)));
    }
    updateDataLogLiveUi();
    syncDataLogTimers();
    renderDataLogList();

    document.getElementById("dlog-empty-state").classList.add("hidden");
    document.getElementById("dlog-viewer-content").classList.remove("hidden");
    document.getElementById("dlog-active-title").textContent = `${session} / ${file}`;
    document.getElementById("dlog-active-meta").textContent = "Loading CSV...";

    const dlBtn = document.getElementById("btn-dlog-download-csv");
    dlBtn.classList.remove("hidden");
    dlBtn.href = buildDataLogCsvUrl(session, file, true);
    dlBtn.download = `${session}_${file}`;
    document.getElementById("btn-dlog-delete-active-csv").classList.remove("hidden");
    document.getElementById("btn-dlog-delete-active-session").classList.remove("hidden");

    try {
      const resp = await fetch(buildDataLogCsvUrl(session, file, false), { cache: "no-store" });
      if (!resp.ok) {
        const errText = await resp.text();
        throw new Error(errText || `HTTP ${resp.status}`);
      }
      const hdrSize = resp.headers.get("X-File-Size");
      const text = await resp.text();
      if (dm.activeSession !== session || dm.activeFile !== file) return;

      const parsed = parseCsvText(text);
      const parsedByteSize = hdrSize !== null && Number.isFinite(Number(hdrSize)) ? Number(hdrSize) : new Blob([text]).size;
      parsed.sizeBytes = parsedByteSize;
      dm.byteOffset = parsedByteSize;
      dm.csv = parsed;
      dm.zoomRange = null;
      dm.hoverIdx = -1;
      dm.tablePage = dm.liveMode ? Math.max(0, Math.ceil(parsed.rowCount / dm.tablePageSize) - 1) : 0;

      // Determine X axis column (keep time_stamp even when file currently has 0 data rows!)
      let xCol = parsed.headers.indexOf("time_stamp");
      if (xCol < 0) {
        xCol = parsed.numericCols.length > 0 ? parsed.numericCols[0] : -1;
      }
      if (prevXIdxMode) {
        xCol = -1;
      } else if (prevXName) {
        const idx = parsed.headers.indexOf(prevXName);
        if (idx >= 0 && parsed.numericCols.includes(idx)) xCol = idx;
      }
      dm.xCol = xCol;

      if (prevSelectedNames && prevSelectedNames.length > 0) {
        dm.selectedCols = new Set();
        for (const name of prevSelectedNames) {
          const idx = parsed.headers.indexOf(name);
          if (idx >= 0 && idx !== dm.xCol && parsed.numericCols.includes(idx)) dm.selectedCols.add(idx);
        }
      } else {
        dm.selectedCols = pickDefaultDataLogCols(parsed, dm.xCol);
      }

      updateDataLogMeta();
      buildDataLogAxisAndChips();
      applyDataLogViewMode(dm.viewMode);
      renderDataLogTable();
      syncDataLogTimers();
      requestAnimationFrame(() => renderDataLogPlot());
    } catch (err) {
      document.getElementById("dlog-active-meta").textContent = `Load error: ${err.message}`;
      showToast(`CSV 読み込みエラー: ${err.message}`, "error");
    } finally {
      dm.loading = false;
    }
  }

  function buildDataLogAxisAndChips() {
    const dm = state.system.dataLogMgr;
    const csv = dm.csv;
    if (!csv) return;

    const xSel = document.getElementById("dlog-x-select");
    xSel.innerHTML = "";
    const idxOpt = document.createElement("option");
    idxOpt.value = "-1";
    idxOpt.textContent = "row_index";
    xSel.appendChild(idxOpt);
    for (const c of csv.numericCols) {
      const opt = document.createElement("option");
      opt.value = String(c);
      opt.textContent = csv.headers[c];
      xSel.appendChild(opt);
    }
    xSel.value = String(dm.xCol);

    const hasXY = csv.headers.includes("x_t") && csv.headers.includes("y_t");
    document.getElementById("btn-dlog-xy-preset").classList.toggle("hidden", !hasXY);

    const chipsEl = document.getElementById("dlog-series-chips");
    chipsEl.innerHTML = "";
    let colorIdx = 0;
    for (const c of csv.numericCols) {
      if (c === dm.xCol) continue;
      const color = getDlogSeriesColor(colorIdx++);
      const chip = document.createElement("button");
      chip.type = "button";
      chip.className = "dlog-chip" + (dm.selectedCols.has(c) ? " active" : "");
      chip.style.setProperty("--chip-color", color);
      chip.dataset.col = String(c);
      chip.innerHTML = `<span class="dlog-chip-dot"></span><span>${csv.headers[c]}</span>`;
      chip.addEventListener("click", () => {
        if (dm.selectedCols.has(c)) dm.selectedCols.delete(c);
        else dm.selectedCols.add(c);
        chip.classList.toggle("active", dm.selectedCols.has(c));
        renderDataLogPlot();
      });
      chipsEl.appendChild(chip);
    }
  }

  function applyDataLogViewMode(mode) {
    const dm = state.system.dataLogMgr;
    dm.viewMode = mode;
    document.querySelectorAll("#dlog-mode-pill button").forEach((b) => {
      b.classList.toggle("active", b.dataset.dlogMode === mode);
    });
    const plotSec = document.getElementById("dlog-plot-section");
    const tableSec = document.getElementById("dlog-table-section");
    plotSec.classList.toggle("hidden", mode === "table");
    tableSec.classList.toggle("hidden", mode === "plot");
    if (mode !== "table") {
      requestAnimationFrame(() => renderDataLogPlot());
    }
  }

  function getDlogXValue(csv, xCol, r) {
    return xCol < 0 ? r : csv.cols[xCol][r];
  }

  function isMonotonicX(csv, xCol) {
    if (xCol < 0) return true;
    const arr = csv.cols[xCol];
    const n = csv.rowCount;
    if (n <= 2) return true;
    const step = Math.max(1, Math.floor(n / 200));
    let prev = -Infinity;
    for (let i = 0; i < n; i += step) {
      const v = arr[i];
      if (!Number.isFinite(v)) continue;
      if (v < prev - 1e-9) return false;
      prev = v;
    }
    return true;
  }

  function computeDataLogPlotBounds() {
    const dm = state.system.dataLogMgr;
    const csv = dm.csv;
    if (!csv || csv.rowCount === 0) return null;

    const n = csv.rowCount;
    const monotonic = isMonotonicX(csv, dm.xCol);
    let xMin = Infinity, xMax = -Infinity;
    if (dm.zoomRange) {
      xMin = dm.zoomRange.xMin;
      xMax = dm.zoomRange.xMax;
    } else {
      for (let r = 0; r < n; r++) {
        const xv = getDlogXValue(csv, dm.xCol, r);
        if (!Number.isFinite(xv)) continue;
        if (xv < xMin) xMin = xv;
        if (xv > xMax) xMax = xv;
      }
      if (monotonic && dm.liveMode && dm.liveWindowSec > 0 && Number.isFinite(xMax) && Number.isFinite(xMin)) {
        const winStart = xMax - dm.liveWindowSec;
        if (winStart > xMin) xMin = winStart;
      }
    }
    if (!Number.isFinite(xMin) || !Number.isFinite(xMax)) return null;
    if (Math.abs(xMax - xMin) < 1e-9) {
      xMin -= 0.5;
      xMax += 0.5;
    }

    const activeCols = [];
    let colorIdx = 0;
    for (const c of csv.numericCols) {
      if (c === dm.xCol) continue;
      const color = getDlogSeriesColor(colorIdx++);
      if (dm.selectedCols.has(c)) activeCols.push({ col: c, name: csv.headers[c], color });
    }

    let yMin = Infinity, yMax = -Infinity;
    const stats = activeCols.map((s) => ({
      ...s,
      min: Infinity,
      max: -Infinity,
      sum: 0,
      count: 0,
      last: NaN,
    }));

    for (let r = 0; r < n; r++) {
      const xv = getDlogXValue(csv, dm.xCol, r);
      if (!Number.isFinite(xv) || xv < xMin || xv > xMax) continue;
      for (let k = 0; k < stats.length; k++) {
        const yv = csv.cols[stats[k].col][r];
        if (!Number.isFinite(yv)) continue;
        if (yv < yMin) yMin = yv;
        if (yv > yMax) yMax = yv;
        if (yv < stats[k].min) stats[k].min = yv;
        if (yv > stats[k].max) stats[k].max = yv;
        stats[k].sum += yv;
        stats[k].count++;
        stats[k].last = yv;
      }
    }

    if (!Number.isFinite(yMin) || !Number.isFinite(yMax)) {
      yMin = -1;
      yMax = 1;
    } else if (Math.abs(yMax - yMin) < 1e-9) {
      const pad = Math.max(0.5, Math.abs(yMin) * 0.1);
      yMin -= pad;
      yMax += pad;
    } else {
      const pad = (yMax - yMin) * 0.08;
      yMin -= pad;
      yMax += pad;
    }

    return { xMin, xMax, yMin, yMax, stats, monotonic };
  }

  function renderDataLogStats(stats) {
    const strip = document.getElementById("dlog-stats-strip");
    if (!stats || stats.length === 0) {
      strip.innerHTML = `<span style="color:var(--text-dim)">列チップをクリックしてプロット対象を選択してください</span>`;
      return;
    }
    strip.innerHTML = stats
      .map((s) => {
        if (s.count === 0) {
          return `<div class="dlog-stat-item"><span class="dlog-chip-dot" style="opacity:1;background:${s.color}"></span><span class="dlog-stat-name">${s.name}</span><span>no data</span></div>`;
        }
        const mean = s.sum / s.count;
        return `<div class="dlog-stat-item"><span class="dlog-chip-dot" style="opacity:1;background:${s.color}"></span><span class="dlog-stat-name">${s.name}</span><span>min:${s.min.toFixed(3)} max:${s.max.toFixed(3)} avg:${mean.toFixed(3)} last:${s.last.toFixed(3)}</span></div>`;
      })
      .join("");
  }

  function renderDataLogPlot() {
    const dm = state.system.dataLogMgr;
    const csv = dm.csv;
    const wrap = document.getElementById("dlog-canvas-wrap");
    const canvas = document.getElementById("canvas-dlog-plot");
    if (!wrap || !canvas || !csv || dm.viewMode === "table") return;

    const rect = wrap.getBoundingClientRect();
    if (rect.width < 10 || rect.height < 10) return;

    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.floor(rect.width);
    const h = Math.floor(rect.height);
    if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
      canvas.width = Math.floor(w * dpr);
      canvas.height = Math.floor(h * dpr);
    }

    const ctx = canvas.getContext("2d");
    ctx.save();
    ctx.scale(dpr, dpr);

    // Background
    ctx.fillStyle = "#0d1118";
    ctx.fillRect(0, 0, w, h);

    const padL = 58, padR = 16, padT = 14, padB = 28;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);

    const bounds = computeDataLogPlotBounds();
    dm._lastPlotGeom = bounds ? { padL, padR, padT, padB, plotW, plotH, w, h, bounds } : null;

    document.getElementById("btn-dlog-reset-zoom").disabled = !dm.zoomRange;

    if (!bounds || csv.rowCount === 0) {
      ctx.fillStyle = "#64748b";
      ctx.font = "12px monospace";
      ctx.textAlign = "center";
      ctx.fillText("No numeric data to plot", w / 2, h / 2);
      renderDataLogStats([]);
      ctx.restore();
      return;
    }

    renderDataLogStats(bounds.stats);

    const { xMin, xMax, yMin, yMax, stats, monotonic } = bounds;
    const toPxX = (x) => padL + ((x - xMin) / (xMax - xMin)) * plotW;
    const toPxY = (y) => padT + (1 - (y - yMin) / (yMax - yMin)) * plotH;

    // Gridlines & axis labels
    ctx.strokeStyle = "rgba(148, 163, 184, 0.14)";
    ctx.lineWidth = 1;
    ctx.font = "10.5px monospace";
    ctx.fillStyle = "#94a3b8";

    const yTicks = 5;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let i = 0; i <= yTicks; i++) {
      const frac = i / yTicks;
      const yVal = yMin + frac * (yMax - yMin);
      const py = padT + (1 - frac) * plotH;
      ctx.beginPath();
      ctx.moveTo(padL, py);
      ctx.lineTo(padL + plotW, py);
      ctx.stroke();
      ctx.fillText(Math.abs(yVal) >= 1000 ? yVal.toExponential(1) : yVal.toFixed(2), padL - 6, py);
    }

    // Zero line highlight if inside y range
    if (yMin < 0 && yMax > 0) {
      const py0 = toPxY(0);
      ctx.strokeStyle = "rgba(148, 163, 184, 0.35)";
      ctx.beginPath();
      ctx.moveTo(padL, py0);
      ctx.lineTo(padL + plotW, py0);
      ctx.stroke();
    }

    const xTicks = Math.max(3, Math.min(8, Math.floor(plotW / 95)));
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    ctx.strokeStyle = "rgba(148, 163, 184, 0.14)";
    for (let i = 0; i <= xTicks; i++) {
      const frac = i / xTicks;
      const xVal = xMin + frac * (xMax - xMin);
      const px = padL + frac * plotW;
      ctx.beginPath();
      ctx.moveTo(px, padT);
      ctx.lineTo(px, padT + plotH);
      ctx.stroke();
      ctx.fillText(dm.xCol < 0 ? String(Math.round(xVal)) : xVal.toFixed(2), px, padT + plotH + 6);
    }

    // Plot border
    ctx.strokeStyle = "rgba(148, 163, 184, 0.28)";
    ctx.strokeRect(padL, padT, plotW, plotH);

    // Clip plot area and draw series
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, plotW, plotH);
    ctx.clip();

    const n = csv.rowCount;
    for (const s of stats) {
      const yArr = csv.cols[s.col];
      ctx.strokeStyle = s.color;
      ctx.lineWidth = 1.6;
      ctx.beginPath();

      if (monotonic && n > plotW * 2) {
        // Min-max per-pixel envelope decimation for huge monotonic CSVs
        const buckets = Math.max(1, Math.floor(plotW));
        const bMin = new Float64Array(buckets);
        const bMax = new Float64Array(buckets);
        const bHas = new Uint8Array(buckets);
        bMin.fill(Infinity);
        bMax.fill(-Infinity);

        for (let r = 0; r < n; r++) {
          const xv = getDlogXValue(csv, dm.xCol, r);
          if (!Number.isFinite(xv) || xv < xMin || xv > xMax) continue;
          const yv = yArr[r];
          if (!Number.isFinite(yv)) continue;
          const b = Math.min(buckets - 1, Math.max(0, Math.floor(((xv - xMin) / (xMax - xMin)) * buckets)));
          if (yv < bMin[b]) bMin[b] = yv;
          if (yv > bMax[b]) bMax[b] = yv;
          bHas[b] = 1;
        }

        let started = false;
        for (let b = 0; b < buckets; b++) {
          if (!bHas[b]) continue;
          const px = padL + b + 0.5;
          const py1 = toPxY(bMin[b]);
          const py2 = toPxY(bMax[b]);
          if (!started) {
            ctx.moveTo(px, py1);
            if (Math.abs(py2 - py1) > 0.5) ctx.lineTo(px, py2);
            started = true;
          } else {
            ctx.lineTo(px, py1);
            if (Math.abs(py2 - py1) > 0.5) ctx.lineTo(px, py2);
          }
        }
      } else {
        let started = false;
        for (let r = 0; r < n; r++) {
          const xv = getDlogXValue(csv, dm.xCol, r);
          const yv = yArr[r];
          if (!Number.isFinite(xv) || !Number.isFinite(yv)) {
            started = false;
            continue;
          }
          if (monotonic && (xv < xMin || xv > xMax)) continue;
          const px = toPxX(xv);
          const py = toPxY(yv);
          if (!started) {
            ctx.moveTo(px, py);
            started = true;
          } else {
            ctx.lineTo(px, py);
          }
        }
      }
      ctx.stroke();

      // Start/End dots in XY non-monotonic mode
      if (!monotonic && n > 0) {
        let firstIdx = -1, lastIdx = -1;
        for (let r = 0; r < n; r++) {
          if (Number.isFinite(getDlogXValue(csv, dm.xCol, r)) && Number.isFinite(yArr[r])) {
            if (firstIdx < 0) firstIdx = r;
            lastIdx = r;
          }
        }
        if (firstIdx >= 0) {
          ctx.fillStyle = "#22c55e";
          ctx.beginPath();
          ctx.arc(toPxX(getDlogXValue(csv, dm.xCol, firstIdx)), toPxY(yArr[firstIdx]), 4, 0, Math.PI * 2);
          ctx.fill();
        }
        if (lastIdx >= 0 && lastIdx !== firstIdx) {
          ctx.fillStyle = "#ef4444";
          ctx.beginPath();
          ctx.arc(toPxX(getDlogXValue(csv, dm.xCol, lastIdx)), toPxY(yArr[lastIdx]), 4, 0, Math.PI * 2);
          ctx.fill();
        }
      }
    }

    // Hover crosshair & highlight dots
    if (dm.hoverIdx >= 0 && dm.hoverIdx < n) {
      const hx = getDlogXValue(csv, dm.xCol, dm.hoverIdx);
      if (Number.isFinite(hx) && hx >= xMin && hx <= xMax) {
        const px = toPxX(hx);
        ctx.strokeStyle = "rgba(226, 232, 240, 0.45)";
        ctx.setLineDash([4, 3]);
        ctx.beginPath();
        ctx.moveTo(px, padT);
        ctx.lineTo(px, padT + plotH);
        ctx.stroke();
        ctx.setLineDash([]);

        for (const s of stats) {
          const hy = csv.cols[s.col][dm.hoverIdx];
          if (!Number.isFinite(hy)) continue;
          const py = toPxY(hy);
          ctx.fillStyle = s.color;
          ctx.beginPath();
          ctx.arc(px, py, 3.8, 0, Math.PI * 2);
          ctx.fill();
          ctx.strokeStyle = "#0d1118";
          ctx.lineWidth = 1.2;
          ctx.stroke();
        }
      }
    }

    // Drag zoom selection box
    if (dm.dragZoom) {
      const x1 = Math.max(padL, Math.min(padL + plotW, dm.dragZoom.startPx));
      const x2 = Math.max(padL, Math.min(padL + plotW, dm.dragZoom.curPx));
      const bx = Math.min(x1, x2);
      const bw = Math.abs(x2 - x1);
      ctx.fillStyle = "rgba(59, 130, 246, 0.22)";
      ctx.fillRect(bx, padT, bw, plotH);
      ctx.strokeStyle = "rgba(59, 130, 246, 0.85)";
      ctx.lineWidth = 1;
      ctx.strokeRect(bx, padT, bw, plotH);
    }

    ctx.restore();
    ctx.restore();
  }

  function findNearestDataLogRow(xTarget, pxMouse, pyMouse) {
    const dm = state.system.dataLogMgr;
    const csv = dm.csv;
    const geom = dm._lastPlotGeom;
    if (!csv || !geom || csv.rowCount === 0) return -1;

    const { xMin, xMax, yMin, yMax, stats, monotonic } = geom.bounds;
    const n = csv.rowCount;
    if (monotonic) {
      // Binary search on monotonic X
      let lo = 0, hi = n - 1;
      while (lo < hi) {
        const mid = (lo + hi) >> 1;
        const xv = getDlogXValue(csv, dm.xCol, mid);
        if (xv < xTarget) lo = mid + 1;
        else hi = mid;
      }
      if (lo > 0 && Math.abs(getDlogXValue(csv, dm.xCol, lo - 1) - xTarget) < Math.abs(getDlogXValue(csv, dm.xCol, lo) - xTarget)) {
        return lo - 1;
      }
      return lo;
    }

    // Non-monotonic XY mode: nearest screen point among selected series
    const toPxX = (x) => geom.padL + ((x - xMin) / (xMax - xMin)) * geom.plotW;
    const toPxY = (y) => geom.padT + (1 - (y - yMin) / (yMax - yMin)) * geom.plotH;
    const step = Math.max(1, Math.floor(n / 4000));
    let bestIdx = -1, bestDist = Infinity;
    for (let r = 0; r < n; r += step) {
      const xv = getDlogXValue(csv, dm.xCol, r);
      if (!Number.isFinite(xv)) continue;
      const px = toPxX(xv);
      for (const s of stats) {
        const yv = csv.cols[s.col][r];
        if (!Number.isFinite(yv)) continue;
        const py = toPxY(yv);
        const d2 = (px - pxMouse) * (px - pxMouse) + (py - pyMouse) * (py - pyMouse);
        if (d2 < bestDist) {
          bestDist = d2;
          bestIdx = r;
        }
      }
    }
    return bestIdx;
  }

  function renderDataLogTable() {
    const dm = state.system.dataLogMgr;
    const csv = dm.csv;
    const wrap = document.getElementById("dlog-table-wrap");
    const infoEl = document.getElementById("dlog-table-info");
    const pageEl = document.getElementById("dlog-page-label");
    if (!csv || csv.rowCount === 0) {
      infoEl.textContent = "0 rows";
      pageEl.textContent = "0 / 0";
      wrap.innerHTML = `<div class="topic-empty">CSV にデータ行がありません。</div>`;
      return;
    }

    const totalPages = Math.max(1, Math.ceil(csv.rowCount / dm.tablePageSize));
    dm.tablePage = Math.max(0, Math.min(totalPages - 1, dm.tablePage));
    const start = dm.tablePage * dm.tablePageSize;
    const end = Math.min(csv.rowCount, start + dm.tablePageSize);

    infoEl.textContent = `Showing ${(start + 1).toLocaleString()} - ${end.toLocaleString()} / ${csv.rowCount.toLocaleString()} rows`;
    pageEl.textContent = `${dm.tablePage + 1} / ${totalPages}`;
    document.getElementById("btn-dlog-page-first").disabled = dm.tablePage === 0;
    document.getElementById("btn-dlog-page-prev").disabled = dm.tablePage === 0;
    document.getElementById("btn-dlog-page-next").disabled = dm.tablePage >= totalPages - 1;
    document.getElementById("btn-dlog-page-last").disabled = dm.tablePage >= totalPages - 1;

    const table = document.createElement("table");
    table.className = "dlog-table";

    const thead = document.createElement("thead");
    const hr = document.createElement("tr");
    const idxTh = document.createElement("th");
    idxTh.textContent = "#";
    hr.appendChild(idxTh);
    for (const h of csv.headers) {
      const th = document.createElement("th");
      th.textContent = h;
      hr.appendChild(th);
    }
    thead.appendChild(hr);
    table.appendChild(thead);

    const tbody = document.createElement("tbody");
    for (let r = start; r < end; r++) {
      const tr = document.createElement("tr");
      const numTd = document.createElement("td");
      numTd.textContent = String(r + 1);
      tr.appendChild(numTd);
      const row = csv.rawRows[r];
      for (let c = 0; c < csv.headers.length; c++) {
        const td = document.createElement("td");
        td.textContent = row[c] !== undefined ? row[c] : "";
        tr.appendChild(td);
      }
      tbody.appendChild(tr);
    }
    table.appendChild(tbody);
    wrap.innerHTML = "";
    wrap.appendChild(table);
  }

  function openDeleteDataLogsModal(spec) {
    const dm = state.system.dataLogMgr;
    dm.pendingDelete = spec;
    const warnEl = document.getElementById("deldlog-warn-text");
    const listEl = document.getElementById("deldlog-target-list");
    const rmEmptyWrap = document.getElementById("deldlog-remove-empty-wrap");
    const rmEmptyCb = document.getElementById("deldlog-remove-empty-dir");

    if (spec.mode === "file") {
      warnEl.textContent = `CSV ファイル「${spec.session}/${spec.file}」(${formatBytes(spec.sizeBytes || 0)}) を完全に削除しますか？`;
      listEl.textContent = `• ${spec.session}/${spec.file} (${formatBytes(spec.sizeBytes || 0)})`;
      if (rmEmptyWrap) rmEmptyWrap.classList.remove("hidden");
      if (rmEmptyCb) rmEmptyCb.checked = true;
    } else {
      if (rmEmptyWrap) rmEmptyWrap.classList.add("hidden");
      const byName = new Map(dm.sessions.map((s) => [s.name, s]));
      let totalBytes = 0;
      const lines = spec.names.map((n) => {
        const s = byName.get(n);
        if (s) totalBytes += s.size_bytes;
        const tag = s ? (s.empty ? "EMPTY DIR" : `${s.csv_count} CSV, ${formatBytes(s.size_bytes)}`) : "?";
        return `• ${n}/ (${tag})`;
      });
      warnEl.textContent = `${spec.names.length} 件のセッションディレクトリ（中のファイル含む、合計 ${formatBytes(totalBytes)}）を完全に削除しますか？`;
      listEl.textContent = lines.join("\n");
    }

    document.getElementById("btn-deldlog-confirm").disabled = false;
    document.getElementById("modal-delete-datalogs").classList.remove("hidden");
  }

  function closeDeleteDataLogsModal() {
    document.getElementById("modal-delete-datalogs").classList.add("hidden");
    state.system.dataLogMgr.pendingDelete = null;
  }

  // Event listeners for Data Logger tab
  document.getElementById("btn-dlog-refresh").addEventListener("click", requestDataLogList);
  document.getElementById("dlog-dir-input").addEventListener("keydown", (e) => {
    if (e.key === "Enter") requestDataLogList();
  });
  document.getElementById("dlog-search").addEventListener("input", (e) => {
    state.system.dataLogMgr.search = e.target.value.toLowerCase();
    renderDataLogList();
  });
  document.getElementById("dlog-hide-empty").addEventListener("change", (e) => {
    state.system.dataLogMgr.hideEmpty = e.target.checked;
    renderDataLogList();
  });
  document.getElementById("btn-dlog-select-all").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    const q = dm.search;
    for (const s of dm.sessions) {
      if (dm.hideEmpty && s.empty) continue;
      if (q && !s.name.toLowerCase().includes(q) && !(s.files || []).some((f) => f.name.toLowerCase().includes(q))) continue;
      dm.selected.add(s.name);
    }
    renderDataLogList();
  });
  document.getElementById("btn-dlog-select-empty").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    dm.selected.clear();
    for (const s of dm.sessions) {
      if (s.empty) dm.selected.add(s.name);
    }
    renderDataLogList();
  });
  document.getElementById("btn-dlog-delete-empty").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    const names = dm.sessions.filter((s) => s.empty).map((s) => s.name);
    if (names.length > 0) openDeleteDataLogsModal({ mode: "sessions", names });
  });
  document.getElementById("btn-dlog-clear-sel").addEventListener("click", () => {
    state.system.dataLogMgr.selected.clear();
    renderDataLogList();
  });
  document.getElementById("btn-dlog-delete-selected").addEventListener("click", () => {
    const names = Array.from(state.system.dataLogMgr.selected);
    if (names.length > 0) openDeleteDataLogsModal({ mode: "sessions", names });
  });

  document.getElementById("btn-deldlog-close").addEventListener("click", closeDeleteDataLogsModal);
  document.getElementById("btn-deldlog-cancel").addEventListener("click", closeDeleteDataLogsModal);
  document.getElementById("modal-delete-datalogs").addEventListener("click", (e) => {
    if (e.target.id === "modal-delete-datalogs") closeDeleteDataLogsModal();
  });
  document.getElementById("btn-deldlog-confirm").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    const spec = dm.pendingDelete;
    if (!spec) return;
    document.getElementById("btn-deldlog-confirm").disabled = true;
    if (spec.mode === "file") {
      const rmEmptyCb = document.getElementById("deldlog-remove-empty-dir");
      const removeEmpty = rmEmptyCb ? rmEmptyCb.checked : true;
      sendServerAction("data_log_delete_file", {
        dir: dm.dir,
        session: spec.session,
        file: spec.file,
        remove_empty_dir: removeEmpty,
        confirm: true,
      });
    } else {
      sendServerAction("data_log_delete", { dir: dm.dir, names: spec.names, confirm: true });
    }
  });

  document.getElementById("btn-dlog-open-live").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    const target = findLiveDataLogTarget();
    if (target) {
      if (target.session === DLOG_STREAM_SESSION) {
        openRosLiveStream(target.file);
      } else {
        loadDataLogCsv(target.session, target.file, false, true);
      }
    } else if (dm.loggerRunning || dm.loggingActive) {
      dm.liveWaiting = true;
      dm.liveMode = true;
      document.getElementById("dlog-empty-state").classList.remove("hidden");
      document.getElementById("dlog-viewer-content").classList.add("hidden");
      document.querySelector("#dlog-empty-state .dlog-empty-title").textContent = "● LIVE 待機中...";
      document.querySelector("#dlog-empty-state .dlog-empty-sub").textContent =
        "ナビゲーション開始や /data_logger/log への出力が始まると自動でリアルタイムプロットを開きます。";
      showToast("LIVE 待機モードを開始しました（ログ出力開始で自動表示）", "info");
    }
  });
  document.getElementById("btn-dlog-live-toggle").addEventListener("click", () => {
    setDataLogLiveMode(!state.system.dataLogMgr.liveMode);
  });
  document.getElementById("dlog-live-window").addEventListener("change", (e) => {
    const dm = state.system.dataLogMgr;
    dm.liveWindowSec = Math.max(0, Number(e.target.value) || 0);
    dm.zoomRange = null;
    renderDataLogPlot();
  });

  // Draggable sidebar splitter for Data Logger file list
  (() => {
    const splitter = document.getElementById("dlog-splitter");
    const sidebar = document.getElementById("dlog-session-list");
    const split = document.getElementById("dlog-split");
    if (!splitter || !sidebar || !split) return;
    let dragging = false;
    splitter.addEventListener("mousedown", (e) => {
      dragging = true;
      splitter.classList.add("dragging");
      e.preventDefault();
    });
    window.addEventListener("mousemove", (e) => {
      if (!dragging) return;
      const rect = split.getBoundingClientRect();
      const maxW = Math.max(260, rect.width * 0.65);
      const nextW = Math.max(240, Math.min(maxW, e.clientX - rect.left));
      sidebar.style.flexBasis = `${nextW}px`;
      sidebar.style.width = `${nextW}px`;
      renderDataLogPlot();
    });
    window.addEventListener("mouseup", () => {
      if (!dragging) return;
      dragging = false;
      splitter.classList.remove("dragging");
      renderDataLogPlot();
    });
  })();

  document.querySelectorAll("#dlog-mode-pill button").forEach((btn) => {
    btn.addEventListener("click", () => applyDataLogViewMode(btn.dataset.dlogMode));
  });
  document.getElementById("btn-dlog-reload-csv").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    if (dm.activeSession === DLOG_STREAM_SESSION) {
      if (dm.activeFile) openRosLiveStream(dm.activeFile);
      return;
    }
    if (dm.activeSession && dm.activeFile) loadDataLogCsv(dm.activeSession, dm.activeFile, true);
  });
  document.getElementById("btn-dlog-delete-active-csv").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    if (!dm.activeSession || dm.activeSession === DLOG_STREAM_SESSION || !dm.activeFile) return;
    openDeleteDataLogsModal({
      mode: "file",
      session: dm.activeSession,
      file: dm.activeFile,
      sizeBytes: dm.csv ? dm.csv.sizeBytes : 0,
    });
  });
  document.getElementById("btn-dlog-delete-active-session").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    if (!dm.activeSession || dm.activeSession === DLOG_STREAM_SESSION) return;
    openDeleteDataLogsModal({ mode: "sessions", names: [dm.activeSession] });
  });

  document.getElementById("dlog-x-select").addEventListener("change", (e) => {
    const dm = state.system.dataLogMgr;
    dm.xCol = Number(e.target.value);
    dm.zoomRange = null;
    dm.selectedCols.delete(dm.xCol);
    if (dm.selectedCols.size === 0 && dm.csv) {
      dm.selectedCols = pickDefaultDataLogCols(dm.csv, dm.xCol);
    }
    buildDataLogAxisAndChips();
    renderDataLogPlot();
  });

  document.getElementById("btn-dlog-xy-preset").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    if (!dm.csv) return;
    const ix = dm.csv.headers.indexOf("x_t");
    const iy = dm.csv.headers.indexOf("y_t");
    if (ix < 0 || iy < 0) return;
    dm.xCol = ix;
    dm.zoomRange = null;
    dm.selectedCols = new Set([iy]);
    buildDataLogAxisAndChips();
    renderDataLogPlot();
  });

  document.getElementById("btn-dlog-cols-default").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    if (!dm.csv) return;
    dm.selectedCols = pickDefaultDataLogCols(dm.csv, dm.xCol);
    buildDataLogAxisAndChips();
    renderDataLogPlot();
  });
  document.getElementById("btn-dlog-cols-all").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    if (!dm.csv) return;
    dm.selectedCols = new Set(dm.csv.numericCols.filter((c) => c !== dm.xCol));
    buildDataLogAxisAndChips();
    renderDataLogPlot();
  });
  document.getElementById("btn-dlog-cols-none").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    dm.selectedCols.clear();
    buildDataLogAxisAndChips();
    renderDataLogPlot();
  });
  document.getElementById("btn-dlog-reset-zoom").addEventListener("click", () => {
    state.system.dataLogMgr.zoomRange = null;
    renderDataLogPlot();
  });

  document.getElementById("btn-dlog-page-first").addEventListener("click", () => {
    state.system.dataLogMgr.tablePage = 0;
    renderDataLogTable();
  });
  document.getElementById("btn-dlog-page-prev").addEventListener("click", () => {
    state.system.dataLogMgr.tablePage = Math.max(0, state.system.dataLogMgr.tablePage - 1);
    renderDataLogTable();
  });
  document.getElementById("btn-dlog-page-next").addEventListener("click", () => {
    state.system.dataLogMgr.tablePage++;
    renderDataLogTable();
  });
  document.getElementById("btn-dlog-page-last").addEventListener("click", () => {
    const dm = state.system.dataLogMgr;
    if (dm.csv) dm.tablePage = Math.max(0, Math.ceil(dm.csv.rowCount / dm.tablePageSize) - 1);
    renderDataLogTable();
  });

  // Plot Canvas Pointer Interactions (Hover Tooltip, Drag-to-Zoom, Wheel Zoom, DblClick Reset)
  (() => {
    const canvas = document.getElementById("canvas-dlog-plot");
    const tooltip = document.getElementById("dlog-plot-tooltip");
    if (!canvas || !tooltip) return;

    canvas.addEventListener("mousedown", (e) => {
      const dm = state.system.dataLogMgr;
      const geom = dm._lastPlotGeom;
      if (!geom || e.button !== 0) return;
      const rect = canvas.getBoundingClientRect();
      const px = e.clientX - rect.left;
      if (px < geom.padL || px > geom.padL + geom.plotW) return;
      dm.dragZoom = { startPx: px, curPx: px };
      renderDataLogPlot();
    });

    canvas.addEventListener("mousemove", (e) => {
      const dm = state.system.dataLogMgr;
      const geom = dm._lastPlotGeom;
      const csv = dm.csv;
      if (!geom || !csv) return;
      const rect = canvas.getBoundingClientRect();
      const px = e.clientX - rect.left;
      const py = e.clientY - rect.top;

      if (dm.dragZoom) {
        dm.dragZoom.curPx = px;
        tooltip.classList.add("hidden");
        renderDataLogPlot();
        return;
      }

      if (px < geom.padL || px > geom.padL + geom.plotW || py < geom.padT || py > geom.padT + geom.plotH) {
        dm.hoverIdx = -1;
        tooltip.classList.add("hidden");
        renderDataLogPlot();
        return;
      }

      const { xMin, xMax, stats } = geom.bounds;
      const xTarget = xMin + ((px - geom.padL) / geom.plotW) * (xMax - xMin);
      const idx = findNearestDataLogRow(xTarget, px, py);
      dm.hoverIdx = idx;
      renderDataLogPlot();

      if (idx >= 0 && stats.length > 0) {
        const xLabel = dm.xCol < 0 ? "row" : csv.headers[dm.xCol];
        const xVal = getDlogXValue(csv, dm.xCol, idx);
        const lines = [`<div style="color:#94a3b8;margin-bottom:2px">#${idx + 1} &bull; ${xLabel}: ${dm.xCol < 0 ? idx : xVal.toFixed(4)}</div>`];
        for (const s of stats) {
          const yv = csv.cols[s.col][idx];
          lines.push(
            `<div><span style="display:inline-block;width:7px;height:7px;border-radius:50%;background:${s.color};margin-right:5px"></span>${s.name}: <b>${Number.isFinite(yv) ? yv.toFixed(5) : "NaN"}</b></div>`
          );
        }
        tooltip.innerHTML = lines.join("");
        tooltip.classList.remove("hidden");
        const tw = tooltip.offsetWidth || 160;
        const th = tooltip.offsetHeight || 60;
        let tx = px + 14;
        if (tx + tw > rect.width - 8) tx = Math.max(8, px - tw - 14);
        let ty = py - th / 2;
        ty = Math.max(8, Math.min(rect.height - th - 8, ty));
        tooltip.style.left = `${tx}px`;
        tooltip.style.top = `${ty}px`;
      } else {
        tooltip.classList.add("hidden");
      }
    });

    window.addEventListener("mouseup", () => {
      const dm = state.system.dataLogMgr;
      if (!dm.dragZoom) return;
      const geom = dm._lastPlotGeom;
      const { startPx, curPx } = dm.dragZoom;
      dm.dragZoom = null;
      if (geom && Math.abs(curPx - startPx) > 8) {
        const x1 = Math.max(geom.padL, Math.min(geom.padL + geom.plotW, Math.min(startPx, curPx)));
        const x2 = Math.max(geom.padL, Math.min(geom.padL + geom.plotW, Math.max(startPx, curPx)));
        const { xMin, xMax } = geom.bounds;
        const newMin = xMin + ((x1 - geom.padL) / geom.plotW) * (xMax - xMin);
        const newMax = xMin + ((x2 - geom.padL) / geom.plotW) * (xMax - xMin);
        if (newMax > newMin) {
          dm.zoomRange = { xMin: newMin, xMax: newMax };
        }
      }
      renderDataLogPlot();
    });

    canvas.addEventListener("mouseleave", () => {
      const dm = state.system.dataLogMgr;
      dm.hoverIdx = -1;
      tooltip.classList.add("hidden");
      renderDataLogPlot();
    });

    canvas.addEventListener("dblclick", () => {
      state.system.dataLogMgr.zoomRange = null;
      renderDataLogPlot();
    });

    canvas.addEventListener("wheel", (e) => {
      const dm = state.system.dataLogMgr;
      const geom = dm._lastPlotGeom;
      if (!geom) return;
      e.preventDefault();
      const rect = canvas.getBoundingClientRect();
      const px = e.clientX - rect.left;
      const frac = Math.max(0, Math.min(1, (px - geom.padL) / geom.plotW));
      const { xMin, xMax } = geom.bounds;
      const center = xMin + frac * (xMax - xMin);
      const factor = e.deltaY < 0 ? 0.78 : 1.28;
      const span = (xMax - xMin) * factor;
      dm.zoomRange = { xMin: center - frac * span, xMax: center + (1 - frac) * span };
      renderDataLogPlot();
    }, { passive: false });
  })();

  document.querySelectorAll(".manage-subtab").forEach((btn) => {
    btn.addEventListener("click", () => activateManageSubtab(btn.dataset.subtab));
  });

  function requestConfigList(showToastOnDone, forceSendDir = false) {
    const cfg = state.system.cfgMgr;
    const dirInput = document.getElementById("cfg-dir-input");
    if (!cfg.dirInitialized) {
      const savedDir = localStorage.getItem("mpc_nav_config_dir") || "";
      if (savedDir) dirInput.value = savedDir;
      cfg.dirInitialized = true;
    }
    const dir = (dirInput.value || "").trim();
    cfg.showListToast = Boolean(showToastOnDone);
    if (dir || forceSendDir) sendServerAction("config_list", { config_dir: dir });
    else sendServerAction("config_list", {});
  }

  function requestConfigRead(relFile) {
    if (!relFile) return;
    state.system.cfgMgr.activeFile = relFile;
    localStorage.setItem("mpc_nav_config_file", relFile);
    sendServerAction("config_read", { file: relFile });
  }

  function handleConfigList(msg) {
    const cfg = state.system.cfgMgr;
    const dirInput = document.getElementById("cfg-dir-input");
    if (!dirInput.value && msg.config_dir && !localStorage.getItem("mpc_nav_config_dir")) {
      dirInput.value = msg.config_dir;
    }

    cfg.files = Array.isArray(msg.files) ? msg.files : [];
    const sel = document.getElementById("cfg-file-select");
    const prev = cfg.activeFile || sel.value || localStorage.getItem("mpc_nav_config_file") || "";
    sel.innerHTML = "";

    if (cfg.files.length === 0) {
      const opt = document.createElement("option");
      opt.value = "";
      opt.textContent = "(No YAML files found)";
      sel.appendChild(opt);
      document.getElementById("cfg-summary").textContent = "No YAML files found in config directory.";
      document.getElementById("cfg-form-list").innerHTML = `<div class="topic-empty">YAML ファイルが見つかりません。</div>`;
      return;
    }

    let matched = false;
    for (const f of cfg.files) {
      const opt = document.createElement("option");
      opt.value = f.rel_path;
      opt.textContent = f.rel_path;
      if (f.rel_path === prev) matched = true;
      sel.appendChild(opt);
    }
    if (matched) {
      sel.value = prev;
    } else {
      const preferred =
        cfg.files.find((f) => f.rel_path.endsWith("mpc_path_planner_param.yaml")) ||
        cfg.files[0];
      sel.value = preferred.rel_path;
    }
    requestConfigRead(sel.value);
  }

  function handleConfigData(msg) {
    const cfg = state.system.cfgMgr;
    cfg.activeFile = msg.file || cfg.activeFile;
    cfg.fullPath = msg.full_path || "";
    cfg.params = Array.isArray(msg.params) ? msg.params : [];
    cfg.draftValues.clear();
    cfg.rawOriginal = typeof msg.raw === "string" ? msg.raw : "";
    cfg.rawDraft = cfg.rawOriginal;

    document.getElementById("cfg-raw-editor").value = cfg.rawOriginal;
    renderCfgParams();
    updateCfgSaveButtons();
  }

  function getModifiedParams() {
    const cfg = state.system.cfgMgr;
    const changes = [];
    for (const p of cfg.params) {
      if (cfg.draftValues.has(p.key)) {
        const draft = cfg.draftValues.get(p.key);
        if (draft !== p.value) changes.push({ key: p.key, value: draft, orig: p.value });
      }
    }
    return changes;
  }

  function updateCfgSaveButtons() {
    const cfg = state.system.cfgMgr;
    const saveBtn = document.getElementById("btn-cfg-save");
    const discBtn = document.getElementById("btn-cfg-discard");
    const summaryEl = document.getElementById("cfg-summary");
    const navNote = state.system.nav.running ? "  |  ※反映には Nav 再起動が必要" : "";

    if (cfg.mode === "raw") {
      const dirty = cfg.rawDraft !== cfg.rawOriginal;
      saveBtn.disabled = !dirty || !cfg.activeFile;
      discBtn.disabled = !dirty;
      saveBtn.textContent = dirty ? "Save Raw YAML *" : "Save Raw YAML";
      summaryEl.textContent = `${cfg.fullPath || cfg.activeFile}  |  Raw YAML mode${dirty ? " (unsaved)" : ""}${navNote}`;
    } else {
      const changes = getModifiedParams();
      saveBtn.disabled = changes.length === 0 || !cfg.activeFile;
      discBtn.disabled = changes.length === 0;
      saveBtn.textContent = changes.length > 0 ? `Save Changes (${changes.length})` : "Save Changes";
      summaryEl.textContent =
        `${cfg.fullPath || cfg.activeFile}  |  ${cfg.params.length} params` +
        (changes.length > 0 ? `  |  ${changes.length} modified` : "") +
        navNote;
    }
  }

  function setCfgMode(mode) {
    const cfg = state.system.cfgMgr;
    cfg.mode = mode;
    document.getElementById("btn-cfg-mode-form").classList.toggle("active", mode === "form");
    document.getElementById("btn-cfg-mode-raw").classList.toggle("active", mode === "raw");
    document.getElementById("cfg-form-list").classList.toggle("hidden", mode !== "form");
    document.getElementById("cfg-raw-wrap").classList.toggle("hidden", mode !== "raw");
    updateCfgSaveButtons();
  }

  function renderCfgParams() {
    const cfg = state.system.cfgMgr;
    const listEl = document.getElementById("cfg-form-list");
    const q = cfg.search;
    listEl.innerHTML = "";

    const frag = document.createDocumentFragment();
    let visible = 0;

    for (const p of cfg.params) {
      if (q) {
        const hay = `${p.display_key} ${p.key} ${p.comment} ${p.value}`.toLowerCase();
        if (!hay.includes(q)) continue;
      }
      visible++;

      const curDraft = cfg.draftValues.has(p.key) ? cfg.draftValues.get(p.key) : p.value;
      const isMod = curDraft !== p.value;

      const card = document.createElement("div");
      card.className = "param-card" + (isMod ? " modified" : "");

      const info = document.createElement("div");
      info.className = "param-info";

      const keyRow = document.createElement("div");
      keyRow.className = "param-key-row";
      const keySpan = document.createElement("span");
      keySpan.className = "param-key";
      keySpan.textContent = p.display_key;
      const typeBadge = document.createElement("span");
      typeBadge.className = "param-type-badge";
      typeBadge.textContent = `${p.value_type} · L${p.line}`;
      keyRow.appendChild(keySpan);
      keyRow.appendChild(typeBadge);
      info.appendChild(keyRow);

      const curSpan = document.createElement("div");
      curSpan.className = "param-current";
      curSpan.textContent = isMod ? `現在値: ${p.raw_value}  →  変更後: ${curDraft}` : `現在値: ${p.raw_value}`;
      info.appendChild(curSpan);

      if (p.comment) {
        const cmt = document.createElement("div");
        cmt.className = "param-comment";
        cmt.textContent = p.comment;
        info.appendChild(cmt);
      }

      const ctrl = document.createElement("div");
      ctrl.className = "param-control";

      const revertBtn = document.createElement("button");
      revertBtn.className = "mini-btn";
      revertBtn.textContent = "↩";
      revertBtn.title = "Revert to current saved value";
      revertBtn.disabled = !isMod;

      const applyDraft = (newVal) => {
        if (newVal === p.value) cfg.draftValues.delete(p.key);
        else cfg.draftValues.set(p.key, newVal);
        const modNow = newVal !== p.value;
        card.classList.toggle("modified", modNow);
        curSpan.textContent = modNow ? `現在値: ${p.raw_value}  →  変更後: ${newVal}` : `現在値: ${p.raw_value}`;
        revertBtn.disabled = !modNow;
        updateCfgSaveButtons();
      };

      if (p.value_type === "bool") {
        const lbl = document.createElement("label");
        lbl.className = "param-bool-wrap";
        const cb = document.createElement("input");
        cb.type = "checkbox";
        cb.checked = curDraft.toLowerCase() === "true";
        const txt = document.createElement("span");
        txt.textContent = cb.checked ? "true" : "false";
        cb.addEventListener("change", () => {
          const v = cb.checked ? "true" : "false";
          txt.textContent = v;
          applyDraft(v);
        });
        revertBtn.addEventListener("click", () => {
          cb.checked = p.value.toLowerCase() === "true";
          txt.textContent = cb.checked ? "true" : "false";
          applyDraft(p.value);
        });
        lbl.appendChild(cb);
        lbl.appendChild(txt);
        ctrl.appendChild(lbl);
      } else {
        const inp = document.createElement("input");
        inp.className = "param-input";
        inp.type = "text";
        if (p.value_type === "int" || p.value_type === "float") inp.inputMode = "decimal";
        inp.value = curDraft;
        inp.addEventListener("input", () => applyDraft(inp.value));
        revertBtn.addEventListener("click", () => {
          inp.value = p.value;
          applyDraft(p.value);
        });
        ctrl.appendChild(inp);
      }

      ctrl.appendChild(revertBtn);
      card.appendChild(info);
      card.appendChild(ctrl);
      frag.appendChild(card);
    }

    if (visible === 0) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent = cfg.params.length === 0 ? "編集可能なパラメータが見つかりません。" : "条件に一致するパラメータがありません。";
      listEl.appendChild(empty);
    } else {
      listEl.appendChild(frag);
    }
    updateCfgSaveButtons();
  }

  document.getElementById("cfg-file-select").addEventListener("change", (e) => requestConfigRead(e.target.value));
  document.getElementById("btn-cfg-reload").addEventListener("click", () => {
    const file = document.getElementById("cfg-file-select").value;
    if (file) requestConfigRead(file);
    else requestConfigList(true);
  });

  function applyConfigDir() {
    const dir = (document.getElementById("cfg-dir-input").value || "").trim();
    if (dir) localStorage.setItem("mpc_nav_config_dir", dir);
    else localStorage.removeItem("mpc_nav_config_dir");
    requestConfigList(true, true);
  }
  document.getElementById("btn-cfg-apply-dir").addEventListener("click", applyConfigDir);
  document.getElementById("cfg-dir-input").addEventListener("keydown", (e) => {
    if (e.key === "Enter") applyConfigDir();
  });

  document.getElementById("cfg-search").addEventListener("input", (e) => {
    state.system.cfgMgr.search = e.target.value.toLowerCase();
    renderCfgParams();
  });
  document.getElementById("btn-cfg-mode-form").addEventListener("click", () => setCfgMode("form"));
  document.getElementById("btn-cfg-mode-raw").addEventListener("click", () => setCfgMode("raw"));

  document.getElementById("cfg-raw-editor").addEventListener("input", (e) => {
    state.system.cfgMgr.rawDraft = e.target.value;
    updateCfgSaveButtons();
  });

  document.getElementById("btn-cfg-discard").addEventListener("click", () => {
    const cfg = state.system.cfgMgr;
    if (cfg.mode === "raw") {
      cfg.rawDraft = cfg.rawOriginal;
      document.getElementById("cfg-raw-editor").value = cfg.rawOriginal;
      updateCfgSaveButtons();
    } else {
      cfg.draftValues.clear();
      renderCfgParams();
    }
  });

  document.getElementById("btn-cfg-save").addEventListener("click", () => {
    const cfg = state.system.cfgMgr;
    if (!cfg.activeFile) return;

    document.getElementById("btn-cfg-save").disabled = true;
    if (cfg.mode === "raw") {
      sendServerAction("config_save_raw", { file: cfg.activeFile, raw: cfg.rawDraft });
    } else {
      const changes = getModifiedParams();
      if (changes.length === 0) return;
      sendServerAction("config_save_params", {
        file: cfg.activeFile,
        keys: changes.map((c) => c.key),
        values: changes.map((c) => c.value),
      });
    }
  });

  // =========================================================================
  // 8.8 Telemetry HUD & WebSocket Loop
  // =========================================================================
  let lastFpsVal = 0;

  function updateHudSummary() {
    const st = state.nav.status || "standby";
    const ms = Number(state.nav.solve_time_ms) || 0;
    const cpuPart = state.system.metrics ? `CPU ${Math.round(state.system.metrics.cpu)}% • ` : "";
    document.getElementById("hud-summary").textContent =
      `${cpuPart}${st} • ${ms.toFixed(1)}ms • ${lastFpsVal}fps`;
  }

  function updateTelemetryHud() {
    const st = (state.nav.status || "standby").toLowerCase();
    const knownClass = ["running", "standby", "end", "reset", "error"].includes(st) ? st : "standby";
    document.getElementById("stat-nav").innerHTML =
      `<span class="nav-status-pill ${knownClass}">${state.nav.status || "standby"}</span> (${(state.nav.planner || "ilqr").toUpperCase()})`;

    const tw = state.twist;
    const twistClass = tw.ems ? "estop" : (tw.mode === "manual" ? "manual" : "auto");
    const twistLabel = tw.ems ? "E-STOP" : (tw.mode === "manual" ? "MANUAL" : "AUTO");
    document.getElementById("stat-twist").innerHTML =
      `<span class="twist-status-pill ${twistClass}">${twistLabel}</span>`;

    const ms = Number(state.nav.solve_time_ms) || 0;
    document.getElementById("stat-solve").textContent = `${ms.toFixed(2)} ms`;
    document.getElementById("stat-vel").textContent =
      `v:${(Number(state.nav.vx) || 0).toFixed(2)} w:${(Number(state.nav.w) || 0).toFixed(2)}`;
    document.getElementById("stat-pos").textContent =
      `${state.robotPos[0].toFixed(2)}, ${state.robotPos[1].toFixed(2)}, ${state.robotPos[2].toFixed(2)}`;
    document.getElementById("stat-yaw").textContent = `${((state.robotYaw * 180) / Math.PI).toFixed(1)}°`;

    if (state.nav.goal) {
      const g = state.nav.goal;
      document.getElementById("stat-goal").textContent =
        `(${g.x.toFixed(2)}, ${g.y.toFixed(2)}, ${g.z.toFixed(2)})`;
    } else {
      document.getElementById("stat-goal").textContent = "none";
    }

    document.getElementById("stat-data").textContent =
      `Pts:${state.counts.cloud} / MPPI:${state.counts.samples}`;
    updateHudSummary();
  }

  function connectWebSocket() {
    if (reconnectTimer) {
      clearTimeout(reconnectTimer);
      reconnectTimer = null;
    }
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    const url = `${proto}//${location.host}/ws`;
    setConnStatus("connecting");

    ws = new WebSocket(url);
    ws.binaryType = "arraybuffer";

    ws.onopen = () => setConnStatus("connected");
    ws.onmessage = (ev) => {
      if (ev.data instanceof ArrayBuffer) handleBinaryFrame(ev.data);
      else if (typeof ev.data === "string") handleTextFrame(ev.data);
    };
    ws.onerror = () => ws.close();
    ws.onclose = () => {
      setConnStatus("disconnected");
      stopJoystickNow(false);
      reconnectTimer = setTimeout(connectWebSocket, 1500);
    };
  }

  // =========================================================================
  // 9. Animation Loop
  // =========================================================================
  let frameCount = 0;
  let lastFpsTime = performance.now();

  function tick(now) {
    if (state.activeTab === "nav3d") {
      scene3d.render();
    } else if (state.activeTab === "grid") {
      grid2d.render();
    }

    frameCount++;
    if (now - lastFpsTime >= 1000) {
      const fps = Math.round((frameCount * 1000) / (now - lastFpsTime));
      lastFpsVal = fps;
      document.getElementById("stat-fps").textContent = `${fps} fps (${state.clients} cl)`;
      updateHudSummary();
      frameCount = 0;
      lastFpsTime = now;
    }

    requestAnimationFrame(tick);
  }

  function updatePoseLockUi() {
    const overlay = document.getElementById("pose-lock-overlay");
    const titleEl = document.getElementById("pose-lock-title");
    const subEl = document.getElementById("pose-lock-sub");
    const btnSlam = document.getElementById("btn-pose-goto-slam");
    const btnLoc = document.getElementById("btn-pose-goto-loc");
    const btnSetGoal = document.getElementById("btn-set-goal-mode");
    const btnGoalXy = document.getElementById("btn-goal-popover");

    const ready = Boolean(state.poseReady);
    const onMapTab = (state.activeTab === "nav3d" || state.activeTab === "grid");

    if (btnSetGoal) btnSetGoal.disabled = !ready;
    if (btnGoalXy) btnGoalXy.disabled = !ready;
    if (!ready && state.goalMode) {
      setGoalMode(false);
    }
    if (!ready) {
      const popGoal = document.getElementById("popover-goal");
      if (popGoal) popGoal.classList.add("hidden");
    }

    if (!overlay) return;
    if (ready || !onMapTab) {
      overlay.classList.add("hidden");
      return;
    }

    const reason = state.poseReason || "no_localization_source";
    if (reason === "localization_no_map") {
      if (titleEl) titleEl.textContent = "事前地図が読み込まれていません";
      if (subEl) subEl.textContent = "Localization 画面で事前地図を読み込み、初期位置合わせを完了してから自律移動を開始してください。";
      if (btnSlam) btnSlam.className = "solid-btn";
      if (btnLoc) btnLoc.className = "solid-btn primary";
    } else if (reason === "localization_uninitialized") {
      if (titleEl) titleEl.textContent = "初期位置合わせが未完了です";
      if (subEl) subEl.textContent = "Localization 画面で初期位置合わせ（PF）を完了してから自律移動を開始してください。";
      if (btnSlam) btnSlam.className = "solid-btn";
      if (btnLoc) btnLoc.className = "solid-btn primary";
    } else if (reason === "slam_waiting_tf") {
      if (titleEl) titleEl.textContent = "SLAM の自己位置を待機中";
      if (subEl) subEl.textContent = "SLAM からの自己位置（map -> base_link）が確定するまで自律移動を開始できません。SLAM 画面で状態を確認してください。";
      if (btnSlam) btnSlam.className = "solid-btn primary";
      if (btnLoc) btnLoc.className = "solid-btn";
    } else {
      if (titleEl) titleEl.textContent = "自己位置が確定していません";
      if (subEl) subEl.textContent = "SLAM または Localization が起動していないか自己位置が未確定です。どちらかの画面へ移動して起動・位置合わせを行ってください。";
      if (btnSlam) btnSlam.className = "solid-btn primary";
      if (btnLoc) btnLoc.className = "solid-btn primary";
    }
    overlay.classList.remove("hidden");
  }

  (function bindPoseLockButtons() {
    const btnSlam = document.getElementById("btn-pose-goto-slam");
    const btnLoc = document.getElementById("btn-pose-goto-loc");
    if (btnSlam) {
      btnSlam.addEventListener("click", () => {
        const peer = state.system.viewers.rosPeers.get("simple_slam");
        window.location.href = buildViewerUrl((peer && peer.port) || 8080);
      });
    }
    if (btnLoc) {
      btnLoc.addEventListener("click", () => {
        const peer = state.system.viewers.rosPeers.get("simple_localization");
        window.location.href = buildViewerUrl((peer && peer.port) || 8082);
      });
    }
  })();

  // =========================================================================
  // 8.6 Runtime Plugins Dropdown & Floating Viewers (person_follower / explorer)
  // =========================================================================
  let pfFrameTimer = null;
  let pfFrameInFlight = false;
  let pfLastObjectUrl = null;
  let pfLastSeq = -1;
  let pfFpsCount = 0;
  let pfFpsLastMs = 0;

  function updateActiveModeBadge() {
    const badge = document.getElementById("active-mode-badge");
    const lbl = document.getElementById("active-mode-label");
    if (!badge || !lbl) return;
    const m = state.system.activeMode || "none";
    const pfAv = Boolean(state.system.plugins && state.system.plugins.person_follower && state.system.plugins.person_follower.available);
    if (m === "slam") {
      badge.className = "active-mode-badge slam";
      lbl.textContent = pfAv ? "SLAM + 人追従" : "SLAM 実行中";
    } else if (m === "localization") {
      badge.className = "active-mode-badge localization";
      lbl.textContent = "Localization 実行中";
    } else if (pfAv) {
      badge.className = "active-mode-badge slam";
      lbl.textContent = "人追従 (ローカル)";
    } else {
      badge.className = "active-mode-badge idle";
      lbl.textContent = "待機中";
    }
  }

  function formatPfStatus(pf) {
    const st = (pf && pf.status) || "stopped";
    if (!pf || !pf.enabled || st === "stopped") {
      return { text: "停止中", cls: "idle" };
    }
    if (st.startsWith("tracking")) {
      return { text: pf.locked_id >= 0 ? `追従中 (ID:${pf.locked_id})` : "追従中", cls: "active" };
    }
    if (st.startsWith("holding")) {
      return { text: pf.locked_id >= 0 ? `保持待機 (ID:${pf.locked_id})` : "保持待機", cls: "active" };
    }
    if (st.startsWith("coasting")) {
      return { text: "予測追従", cls: "warn" };
    }
    if (st === "lost_waiting") {
      return { text: "ロスト待機", cls: "warn" };
    }
    if (st === "no_image") {
      return { text: "映像未受信", cls: "danger" };
    }
    return { text: "探索中", cls: "warn" };
  }

  function formatExplorerStatus(exp) {
    const st = (exp && exp.state) || "idle";
    switch (st) {
      case "exploring": return { text: "探索中", cls: "active" };
      case "initializing": return { text: "初期化中", cls: "warn" };
      case "returning_home": return { text: "帰還中", cls: "warn" };
      case "paused": return { text: "一時停止", cls: "warn" };
      case "completed": return { text: "探索完了", cls: "active" };
      default: return { text: "待機中", cls: "idle" };
    }
  }

  function getPluginVisible(pluginKey, defaultVis = true) {
    const p = state.system.plugins;
    const norm = pluginKey === "slam_explorer" ? "explorer" : pluginKey;
    if (typeof p.visible[norm] === "boolean") return p.visible[norm];
    const saved = localStorage.getItem(`mpc_nav_plugin_vis_${norm}`);
    const val = saved === null ? Boolean(defaultVis) : (saved !== "false");
    p.visible[norm] = val;
    return val;
  }

  function applyPluginsPayload(msg) {
    const p = state.system.plugins;
    if (msg.plugins) {
      if (msg.plugins.person_follower) Object.assign(p.person_follower, msg.plugins.person_follower);
      if (msg.plugins.explorer) Object.assign(p.explorer, msg.plugins.explorer);
    }
    if (Array.isArray(msg.plugin_list)) {
      p.list = msg.plugin_list;
    }
    if (typeof msg.plugins_config_path === "string" && msg.plugins_config_path) {
      p.configPath = msg.plugins_config_path;
    }
    updateActiveModeBadge();
    updatePluginsUi();
    if (state.activeTab === "manage" && state.system.manageSubtab === "plugins") {
      renderPluginsManagerList();
    }
  }

  function setPluginVisible(pluginKey, visible) {
    const p = state.system.plugins;
    const norm = pluginKey === "slam_explorer" ? "explorer" : pluginKey;
    p.visible[norm] = Boolean(visible);
    localStorage.setItem(`mpc_nav_plugin_vis_${norm}`, visible ? "true" : "false");
    updatePluginsUi();
  }

  function positionPluginsPopover() {
    const btn = document.getElementById("btn-plugins-panel");
    const pop = document.getElementById("popover-plugins");
    if (!btn || !pop) return;
    const r = btn.getBoundingClientRect();
    const w = Math.min(310, window.innerWidth - 16);
    const left = Math.max(8, Math.min(r.left, window.innerWidth - w - 8));
    pop.style.left = `${left}px`;
    pop.style.right = "auto";
    pop.style.top = `${r.bottom + 6}px`;
  }

  function getAvailablePluginsList() {
    const p = state.system.plugins;
    if (Array.isArray(p.list) && p.list.length > 0) {
      return p.list.filter((item) => Boolean(item.available));
    }
    const fallback = [];
    if (p.person_follower.available) {
      fallback.push({
        id: "person_follower",
        name: "人追従 (Person Follower)",
        ui_type: "person_follower",
        default_visible: true,
        available: true,
        enabled: p.person_follower.enabled,
        status: p.person_follower.status,
      });
    }
    if (p.explorer.available) {
      fallback.push({
        id: "slam_explorer",
        name: "自動探索 (Auto Explorer)",
        ui_type: "explorer",
        default_visible: true,
        available: true,
        enabled: ["exploring", "initializing", "returning_home"].includes(p.explorer.state),
        status: p.explorer.state,
      });
    }
    return fallback;
  }

  function renderPluginsDropdown() {
    const list = document.getElementById("plugin-dropdown-list");
    if (!list) return;
    const p = state.system.plugins;
    const avail = getAvailablePluginsList();

    list.innerHTML = "";
    if (avail.length === 0) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent = "有効なプラグインはありません";
      list.appendChild(empty);
      return;
    }

    for (const item of avail) {
      let subText = item.status || "idle";
      let isActive = Boolean(item.enabled);
      if (item.id === "person_follower") {
        const st = formatPfStatus(p.person_follower);
        subText = `${st.text} / ${p.person_follower.backend || "camera"}`;
        isActive = Boolean(p.person_follower.enabled);
      } else if (item.id === "slam_explorer") {
        const st = formatExplorerStatus(p.explorer);
        subText = st.text;
        isActive = ["exploring", "initializing", "returning_home"].includes(p.explorer.state);
      }

      const row = document.createElement("div");
      row.className = "plugin-row";

      const info = document.createElement("div");
      info.className = "plugin-row-info";
      const title = document.createElement("div");
      title.className = "plugin-row-title";
      const dot = document.createElement("span");
      dot.className = "mini-dot" + (isActive ? " running" : "");
      const nameSpan = document.createElement("span");
      nameSpan.textContent = item.name || item.id;
      title.appendChild(dot);
      title.appendChild(nameSpan);

      const sub = document.createElement("div");
      sub.className = "plugin-row-sub";
      sub.textContent = subText;
      info.appendChild(title);
      info.appendChild(sub);

      const sw = document.createElement("label");
      sw.className = "plugin-switch";
      sw.title = `${item.name || item.id} の表示を ON / OFF`;
      const cb = document.createElement("input");
      cb.type = "checkbox";
      cb.checked = getPluginVisible(item.id, item.default_visible !== false);
      cb.addEventListener("change", () => {
        setPluginVisible(item.id, cb.checked);
      });
      const slider = document.createElement("span");
      slider.className = "plugin-switch-slider";
      sw.appendChild(cb);
      sw.appendChild(slider);

      row.appendChild(info);
      row.appendChild(sw);
      list.appendChild(row);
    }
  }

  function startPfFrameLoop() {
    if (pfFrameTimer) return;
    pfFpsCount = 0;
    pfFpsLastMs = performance.now();
    const poll = async () => {
      const p = state.system.plugins;
      const box = document.getElementById("plugin-person-follower");
      const shouldRun = Boolean(p.person_follower.available && p.visible.person_follower && box && !box.classList.contains("hidden"));
      if (!shouldRun) {
        stopPfFrameLoop();
        return;
      }
      if (!pfFrameInFlight) {
        pfFrameInFlight = true;
        try {
          const res = await fetch(`/api/plugins/person_follower/frame.jpg?t=${Date.now()}`, { cache: "no-store" });
          const imgEl = document.getElementById("pf-cam-img");
          const phEl = document.getElementById("pf-cam-placeholder");
          const fpsEl = document.getElementById("pf-fps-badge");
          if (res.status === 200) {
            const seq = Number(res.headers.get("X-Frame-Seq") || "-1");
            const blob = await res.blob();
            if (imgEl && blob.size > 0) {
              const url = URL.createObjectURL(blob);
              imgEl.src = url;
              imgEl.classList.remove("hidden");
              if (phEl) phEl.classList.add("hidden");
              if (pfLastObjectUrl) URL.revokeObjectURL(pfLastObjectUrl);
              pfLastObjectUrl = url;
              if (seq !== pfLastSeq) {
                pfLastSeq = seq;
                pfFpsCount++;
              }
              const now = performance.now();
              if (now - pfFpsLastMs >= 1000) {
                const fps = Math.round((pfFpsCount * 1000) / (now - pfFpsLastMs));
                if (fpsEl) {
                  fpsEl.textContent = `${fps} fps`;
                  fpsEl.classList.remove("hidden");
                }
                pfFpsCount = 0;
                pfFpsLastMs = now;
              }
            }
          } else if (res.status === 204) {
            if (imgEl) imgEl.classList.add("hidden");
            if (phEl) phEl.classList.remove("hidden");
            if (fpsEl) fpsEl.classList.add("hidden");
          }
        } catch {
          // ignore transient network errors
        } finally {
          pfFrameInFlight = false;
        }
      }
    };
    poll();
    pfFrameTimer = setInterval(poll, 100);
  }

  function stopPfFrameLoop() {
    if (pfFrameTimer) {
      clearInterval(pfFrameTimer);
      pfFrameTimer = null;
    }
    pfFrameInFlight = false;
    if (pfLastObjectUrl) {
      URL.revokeObjectURL(pfLastObjectUrl);
      pfLastObjectUrl = null;
    }
  }

  const customPluginFrameTimers = new Map();

  function syncCustomPluginOverlays(availList) {
    const host = document.getElementById("custom-plugins-host");
    if (!host) return;
    const customAvail = availList.filter((item) => item.id !== "person_follower" && item.id !== "slam_explorer");
    const keepIds = new Set(customAvail.map((item) => item.id));

    // Remove stale overlays
    host.querySelectorAll(".plugin-custom-overlay").forEach((el) => {
      const pid = el.dataset.pluginId;
      if (!keepIds.has(pid)) {
        const tm = customPluginFrameTimers.get(pid);
        if (tm) {
          clearInterval(tm.timer);
          if (tm.url) URL.revokeObjectURL(tm.url);
          customPluginFrameTimers.delete(pid);
        }
        el.remove();
      }
    });

    for (const item of customAvail) {
      const show = getPluginVisible(item.id, item.default_visible !== false);
      let box = host.querySelector(`.plugin-custom-overlay[data-plugin-id="${item.id}"]`);
      if (!box) {
        box = document.createElement("div");
        box.className = "plugin-overlay plugin-custom-overlay";
        box.dataset.pluginId = item.id;
        box.id = `plugin-custom-${item.id}`;
        box.innerHTML = `
          <div class="plugin-drag-bar" id="drag-custom-${item.id}" title="ドラッグで移動">
            <div class="plugin-title-wrap">
              <span class="mini-dot" data-role="dot"></span>
              <span class="plugin-title" data-role="title"></span>
              <span class="plugin-state-pill idle" data-role="pill"></span>
            </div>
            <div class="plugin-header-actions">
              <button type="button" class="icon-btn" data-role="close" title="非表示">&times;</button>
            </div>
          </div>
          <div class="plugin-custom-desc hidden" data-role="desc"></div>
          <div class="plugin-pf-video-wrap hidden" data-role="video-wrap">
            <img data-role="img" class="hidden" alt="Plugin Camera Feed" />
            <div class="plugin-pf-placeholder" data-role="ph">映像を待機中...</div>
          </div>
          <div class="plugin-btn-row" data-role="actions"></div>
        `;
        host.appendChild(box);
        box.querySelector('[data-role="close"]').addEventListener("click", () => setPluginVisible(item.id, false));
        makeDraggableOverlay(box.id, `drag-custom-${item.id}`);
      }

      box.classList.toggle("hidden", !show);
      box.querySelector('[data-role="title"]').textContent = item.name || item.id;
      const dot = box.querySelector('[data-role="dot"]');
      dot.className = "mini-dot" + (item.enabled ? " running" : "");
      const pill = box.querySelector('[data-role="pill"]');
      pill.textContent = item.status || "idle";
      pill.className = "plugin-state-pill " + (item.enabled ? "active" : "idle");

      const descEl = box.querySelector('[data-role="desc"]');
      if (item.description) {
        descEl.textContent = item.description;
        descEl.classList.remove("hidden");
      } else {
        descEl.classList.add("hidden");
      }

      const actsEl = box.querySelector('[data-role="actions"]');
      const actsSig = (item.actions || []).map((a) => `${a.id}:${a.label}:${a.style}`).join("|");
      if (actsEl.dataset.sig !== actsSig) {
        actsEl.dataset.sig = actsSig;
        actsEl.innerHTML = "";
        for (const a of (item.actions || [])) {
          const btn = document.createElement("button");
          btn.type = "button";
          btn.className = "solid-btn" + (a.style === "primary" ? " primary" : (a.style === "danger" ? " danger" : ""));
          btn.textContent = a.label || a.id;
          btn.addEventListener("click", () => {
            sendServerAction("plugin_control", { plugin_id: item.id, cmd: a.id });
          });
          actsEl.appendChild(btn);
        }
      }

      const vwrap = box.querySelector('[data-role="video-wrap"]');
      const wantImg = Boolean(item.has_image && show);
      vwrap.classList.toggle("hidden", !item.has_image);
      if (wantImg) {
        if (!customPluginFrameTimers.has(item.id)) {
          const entry = { inFlight: false, url: null, timer: null };
          const poll = async () => {
            if (entry.inFlight) return;
            entry.inFlight = true;
            try {
              const res = await fetch(`/api/plugins/frame.jpg?id=${encodeURIComponent(item.id)}&t=${Date.now()}`, { cache: "no-store" });
              const imgEl = box.querySelector('[data-role="img"]');
              const phEl = box.querySelector('[data-role="ph"]');
              if (res.status === 200) {
                const blob = await res.blob();
                if (blob.size > 0 && imgEl) {
                  const u = URL.createObjectURL(blob);
                  imgEl.src = u;
                  imgEl.classList.remove("hidden");
                  if (phEl) phEl.classList.add("hidden");
                  if (entry.url) URL.revokeObjectURL(entry.url);
                  entry.url = u;
                }
              } else if (res.status === 204) {
                if (imgEl) imgEl.classList.add("hidden");
                if (phEl) phEl.classList.remove("hidden");
              }
            } catch {
            } finally {
              entry.inFlight = false;
            }
          };
          poll();
          entry.timer = setInterval(poll, 120);
          customPluginFrameTimers.set(item.id, entry);
        }
      } else if (customPluginFrameTimers.has(item.id)) {
        const entry = customPluginFrameTimers.get(item.id);
        clearInterval(entry.timer);
        if (entry.url) URL.revokeObjectURL(entry.url);
        customPluginFrameTimers.delete(item.id);
      }
    }
  }

  function updatePluginsUi() {
    const p = state.system.plugins;
    const pf = p.person_follower;
    const exp = p.explorer;
    const availList = getAvailablePluginsList();
    const availCount = availList.length;

    const btnPlug = document.getElementById("btn-plugins-panel");
    const dotPlug = document.getElementById("dot-plugins");
    const lblPlug = document.getElementById("label-plugins-btn");
    if (btnPlug) {
      btnPlug.classList.toggle("hidden", availCount === 0);
      if (availCount === 0) {
        const pop = document.getElementById("popover-plugins");
        if (pop) pop.classList.add("hidden");
        btnPlug.classList.remove("active");
      }
    }
    const anyRunning = availList.some((item) => {
      if (item.id === "person_follower") return Boolean(pf.enabled);
      if (item.id === "slam_explorer") return ["exploring", "initializing", "returning_home"].includes(exp.state);
      return Boolean(item.enabled);
    });
    if (dotPlug) dotPlug.className = "mini-dot" + (anyRunning ? " running" : "");
    if (lblPlug) {
      const shownCount = availList.filter((item) => getPluginVisible(item.id, item.default_visible !== false)).length;
      lblPlug.textContent = availCount > 0 ? `Plugins (${shownCount}/${availCount})` : "Plugins";
    }

    renderPluginsDropdown();
    syncCustomPluginOverlays(availList);

    // 1. Person Follower Floating Viewer
    const pfBox = document.getElementById("plugin-person-follower");
    if (pfBox) {
      const showPf = Boolean(pf.available && getPluginVisible("person_follower", true));
      pfBox.classList.toggle("hidden", !showPf);
      pfBox.classList.toggle("large", Boolean(p.pfLarge));
      const sizeBtn = document.getElementById("btn-pf-size");
      if (sizeBtn) sizeBtn.textContent = p.pfLarge ? "縮小" : "拡大";

      if (showPf) {
        const stInfo = formatPfStatus(pf);
        const dot = document.getElementById("pf-status-dot");
        const pill = document.getElementById("pf-state-pill");
        if (dot) dot.className = "mini-dot" + (pf.enabled ? " running" : "");
        if (pill) {
          pill.className = "plugin-state-pill " + stInfo.cls;
          pill.textContent = stInfo.text;
        }
        const vTarget = document.getElementById("pf-val-target");
        const vDist = document.getElementById("pf-val-dist");
        const vTracks = document.getElementById("pf-val-tracks");
        const vBackend = document.getElementById("pf-val-backend");
        if (vTarget) vTarget.textContent = pf.locked_id >= 0 ? `ID:${pf.locked_id}` : "--";
        if (vDist) vDist.textContent = pf.has_target ? `${Number(pf.target_dist_m || 0).toFixed(2)} m` : "-- m";
        if (vTracks) vTracks.textContent = String(pf.track_count || 0);
        if (vBackend) vBackend.textContent = pf.backend || "--";

        const btnToggle = document.getElementById("btn-pf-toggle");
        if (btnToggle) {
          btnToggle.classList.toggle("danger", Boolean(pf.enabled));
          btnToggle.classList.toggle("primary", !pf.enabled);
          btnToggle.textContent = pf.enabled ? "追従停止" : "追従開始";
        }
        startPfFrameLoop();
      } else {
        stopPfFrameLoop();
      }
    }

    // 2. Auto Explorer Floating Panel
    const expBox = document.getElementById("plugin-explorer");
    if (expBox) {
      const showExp = Boolean(exp.available && getPluginVisible("slam_explorer", true));
      expBox.classList.toggle("hidden", !showExp);
      if (showExp) {
        const st = exp.state || "idle";
        const stInfo = formatExplorerStatus(exp);
        const isActive = (st === "exploring" || st === "initializing" || st === "returning_home");
        const dot = document.getElementById("exp-status-dot");
        const pill = document.getElementById("exp-state-pill");
        if (dot) dot.className = "mini-dot" + (isActive ? " running" : "");
        if (pill) {
          pill.className = "plugin-state-pill " + stInfo.cls;
          pill.textContent = stInfo.text;
        }
        const btnToggle = document.getElementById("btn-exp-toggle");
        const btnPause = document.getElementById("btn-exp-pause");
        const btnHome = document.getElementById("btn-exp-home");
        if (btnToggle) {
          btnToggle.classList.toggle("danger", isActive);
          btnToggle.classList.toggle("primary", !isActive);
          btnToggle.textContent = isActive ? "探索停止" : (st === "paused" ? "探索再開" : (st === "completed" ? "再探索" : "探索開始"));
        }
        if (btnPause) {
          const canPause = (st === "exploring");
          btnPause.classList.toggle("hidden", !canPause);
        }
        if (btnHome) {
          const canReturn = (st === "exploring" || st === "paused");
          btnHome.classList.toggle("hidden", !canReturn);
        }
      }
    }
  }

  function makeDraggableOverlay(boxId, handleId) {
    const box = document.getElementById(boxId);
    const bar = document.getElementById(handleId);
    if (!box || !bar) return;
    let dragging = false, startX = 0, startY = 0, origLeft = 0, origTop = 0;
    bar.addEventListener("pointerdown", (e) => {
      if (e.target.closest("button")) return;
      const r = box.getBoundingClientRect();
      const pr = box.parentElement.getBoundingClientRect();
      box.style.left = `${r.left - pr.left}px`;
      box.style.top = `${r.top - pr.top}px`;
      box.style.right = "auto";
      box.style.bottom = "auto";
      box.style.transform = "none";
      origLeft = r.left - pr.left;
      origTop = r.top - pr.top;
      startX = e.clientX;
      startY = e.clientY;
      dragging = true;
      bar.setPointerCapture(e.pointerId);
    });
    bar.addEventListener("pointermove", (e) => {
      if (!dragging) return;
      const pr = box.parentElement.getBoundingClientRect();
      const maxL = Math.max(0, pr.width - box.offsetWidth);
      const maxT = Math.max(0, pr.height - box.offsetHeight);
      const nl = Math.max(0, Math.min(maxL, origLeft + (e.clientX - startX)));
      const nt = Math.max(0, Math.min(maxT, origTop + (e.clientY - startY)));
      box.style.left = `${nl}px`;
      box.style.top = `${nt}px`;
    });
    const endDrag = (e) => {
      if (!dragging) return;
      dragging = false;
      try { bar.releasePointerCapture(e.pointerId); } catch {}
    };
    bar.addEventListener("pointerup", endDrag);
    bar.addEventListener("pointercancel", endDrag);
  }

  function handlePluginsConfig(msg) {
    const p = state.system.plugins;
    p.configPath = msg.path || p.configPath || "";
    p.configRaw = msg.raw || "";
    const pathInp = document.getElementById("plgmgr-path-input");
    const rawEd = document.getElementById("plgmgr-raw-editor");
    if (pathInp) pathInp.value = p.configPath || "(未設定)";
    if (rawEd) rawEd.value = p.configRaw;
    try {
      p.configParsed = JSON.parse(p.configRaw);
    } catch {
      p.configParsed = null;
    }
    renderPluginsManagerList();
  }

  function saveParsedPluginsConfig(obj) {
    const formatted = JSON.stringify(obj, null, 2) + "\n";
    const rawEd = document.getElementById("plgmgr-raw-editor");
    if (rawEd) rawEd.value = formatted;
    sendServerAction("plugins_config_save", { raw: formatted });
  }

  function renderPluginsManagerList() {
    const p = state.system.plugins;
    const box = document.getElementById("plgmgr-list");
    const sum = document.getElementById("plgmgr-summary");
    if (!box) return;
    const parsed = p.configParsed;
    const plugins = (parsed && Array.isArray(parsed.plugins)) ? parsed.plugins : [];
    const availMap = new Map((p.list || []).map((item) => [item.id, Boolean(item.available)]));

    if (sum) {
      const enCnt = plugins.filter((x) => x && x.enabled).length;
      const runCnt = plugins.filter((x) => x && availMap.get(x.id)).length;
      sum.textContent = `登録済み: ${plugins.length} 件 / launch有効: ${enCnt} 件 / 現在起動中: ${runCnt} 件（変更後、次回 launch または再読込で反映）`;
    }

    box.innerHTML = "";
    if (plugins.length === 0) {
      const empty = document.createElement("div");
      empty.className = "topic-empty";
      empty.textContent = "plugins.json にプラグインが登録されていません。「+ プラグイン追加」から追加できます。";
      box.appendChild(empty);
      return;
    }

    plugins.forEach((item, idx) => {
      if (!item || typeof item !== "object") return;
      const isRunning = Boolean(availMap.get(item.id));
      const card = document.createElement("div");
      card.className = "plgmgr-card";

      const head = document.createElement("div");
      head.className = "plgmgr-card-head";
      const title = document.createElement("div");
      title.className = "plgmgr-card-title";
      const dot = document.createElement("span");
      dot.className = "mini-dot" + (isRunning ? " running" : "");
      const nm = document.createElement("span");
      nm.textContent = item.name || item.id;
      const idBadge = document.createElement("span");
      idBadge.className = "plgmgr-card-id";
      idBadge.textContent = item.id;
      title.appendChild(dot);
      title.appendChild(nm);
      title.appendChild(idBadge);

      const pill = document.createElement("span");
      pill.className = "plugin-state-pill " + (isRunning ? "active" : "idle");
      pill.textContent = isRunning ? "実行中" : "未起動";
      head.appendChild(title);
      head.appendChild(pill);

      const desc = document.createElement("div");
      desc.className = "plgmgr-card-desc";
      desc.textContent = item.description || "(説明なし)";

      const meta = document.createElement("div");
      meta.className = "plgmgr-card-meta";
      const viewersTxt = Array.isArray(item.viewers) && item.viewers.length ? item.viewers.join(", ") : "all";
      const launchKind = (item.launch && item.launch.kind) || "none";
      const actCount = (item.ros && Array.isArray(item.ros.actions)) ? item.ros.actions.length : 0;
      meta.textContent = `Viewers: [${viewersTxt}]  •  Launch: ${launchKind}  •  Actions: ${actCount}`;

      const actions = document.createElement("div");
      actions.className = "plgmgr-card-actions";

      const enLabel = document.createElement("label");
      enLabel.className = "ctrl-check inline";
      const enCb = document.createElement("input");
      enCb.type = "checkbox";
      enCb.checked = Boolean(item.enabled);
      enCb.addEventListener("change", () => {
        if (!p.configParsed || !Array.isArray(p.configParsed.plugins)) return;
        p.configParsed.plugins[idx].enabled = enCb.checked;
        saveParsedPluginsConfig(p.configParsed);
      });
      enLabel.appendChild(enCb);
      enLabel.appendChild(document.createTextNode(" launch 時に有効 (enabled)"));

      const delBtn = document.createElement("button");
      delBtn.type = "button";
      delBtn.className = "mini-btn danger";
      delBtn.textContent = "削除";
      delBtn.addEventListener("click", () => {
        if (!p.configParsed || !Array.isArray(p.configParsed.plugins)) return;
        if (!window.confirm(`プラグイン "${item.name || item.id}" (${item.id}) を plugins.json から削除しますか？`)) return;
        p.configParsed.plugins.splice(idx, 1);
        saveParsedPluginsConfig(p.configParsed);
      });

      actions.appendChild(enLabel);
      actions.appendChild(delBtn);

      card.appendChild(head);
      card.appendChild(desc);
      card.appendChild(meta);
      card.appendChild(actions);
      box.appendChild(card);
    });
  }

  (function bindPluginControls() {
    const btnPlugins = document.getElementById("btn-plugins-panel");
    if (btnPlugins) {
      btnPlugins.addEventListener("click", (e) => {
        e.stopPropagation();
        togglePopover("popover-plugins", "btn-plugins-panel", () => {
          positionPluginsPopover();
          renderPluginsDropdown();
        });
      });
    }

    const btnOpenMgr = document.getElementById("btn-open-plugins-mgr");
    if (btnOpenMgr) {
      btnOpenMgr.addEventListener("click", () => {
        closeAllPopovers();
        switchTab("manage");
        activateManageSubtab("plugins");
      });
    }

    const btnReloadPlg = document.getElementById("btn-plgmgr-reload");
    if (btnReloadPlg) {
      btnReloadPlg.addEventListener("click", () => sendServerAction("plugins_config_get", {}));
    }

    const addForm = document.getElementById("plgmgr-add-form");
    const toggleAddForm = (show) => {
      if (addForm) addForm.classList.toggle("hidden", !show);
    };
    const btnAddToggle = document.getElementById("btn-plgmgr-add-toggle");
    if (btnAddToggle) btnAddToggle.addEventListener("click", () => toggleAddForm(addForm && addForm.classList.contains("hidden")));
    const btnAddCancel = document.getElementById("btn-plgmgr-add-cancel");
    if (btnAddCancel) btnAddCancel.addEventListener("click", () => toggleAddForm(false));
    const btnAddClose = document.getElementById("btn-plgmgr-add-close");
    if (btnAddClose) btnAddClose.addEventListener("click", () => toggleAddForm(false));

    const btnAddSubmit = document.getElementById("btn-plgmgr-add-submit");
    if (btnAddSubmit) {
      btnAddSubmit.addEventListener("click", () => {
        const id = (document.getElementById("plg-add-id").value || "").trim();
        if (!id || !/^[A-Za-z0-9_-]+$/.test(id)) {
          showToast("ID は英数字・_・- のみで入力してください", "error");
          return;
        }
        const name = (document.getElementById("plg-add-name").value || "").trim() || id;
        const desc = (document.getElementById("plg-add-desc").value || "").trim();
        const viewers = (document.getElementById("plg-add-viewers").value || "")
          .split(",").map((s) => s.trim()).filter(Boolean);
        const kind = document.getElementById("plg-add-kind").value;
        const pkg = (document.getElementById("plg-add-pkg").value || "").trim();
        const entry = (document.getElementById("plg-add-entry").value || "").trim();
        const detectNode = (document.getElementById("plg-add-node").value || "").trim();
        const statusTopic = (document.getElementById("plg-add-status").value || "").trim();
        const imgTopic = (document.getElementById("plg-add-img").value || "").trim();
        const srvStart = (document.getElementById("plg-add-srv-start").value || "").trim();
        const srvStop = (document.getElementById("plg-add-srv-stop").value || "").trim();
        const enabled = Boolean(document.getElementById("plg-add-enabled").checked);

        const actions = [];
        if (srvStart) actions.push({ id: "start", label: "開始", service: srvStart, style: "primary" });
        if (srvStop) actions.push({ id: "stop", label: "停止", service: srvStop, style: "danger" });

        const launchObj = { kind };
        if (kind === "include") {
          launchObj.package = pkg;
          launchObj.launch_file = entry;
          launchObj.arguments = {};
        } else if (kind === "node") {
          launchObj.package = pkg;
          launchObj.executable = entry;
          launchObj.name = detectNode || id;
          launchObj.parameters = {};
        }

        const newPlugin = {
          id,
          name,
          description: desc,
          enabled,
          viewers: viewers.length ? viewers : ["mpc_navigation"],
          launch: launchObj,
          ui: { type: "generic", default_visible: true },
          ros: {
            detect_nodes: detectNode ? [detectNode] : [],
            detect_service: srvStart || "",
            status_topic: statusTopic,
            info_topic: "",
            image_compressed_topic: imgTopic,
            actions,
          },
        };

        const baseObj = (state.system.plugins.configParsed && Array.isArray(state.system.plugins.configParsed.plugins))
          ? state.system.plugins.configParsed
          : { version: 1, plugins: [] };
        if (baseObj.plugins.some((x) => x && x.id === id)) {
          showToast(`ID "${id}" は既に存在します`, "error");
          return;
        }
        baseObj.plugins.push(newPlugin);
        saveParsedPluginsConfig(baseObj);
        toggleAddForm(false);
      });
    }

    const btnFmt = document.getElementById("btn-plgmgr-format");
    if (btnFmt) {
      btnFmt.addEventListener("click", () => {
        const ed = document.getElementById("plgmgr-raw-editor");
        if (!ed) return;
        try {
          ed.value = JSON.stringify(JSON.parse(ed.value), null, 2) + "\n";
        } catch (e) {
          showToast("JSON 構文エラー: " + e.message, "error");
        }
      });
    }

    const btnSaveRaw = document.getElementById("btn-plgmgr-save-raw");
    if (btnSaveRaw) {
      btnSaveRaw.addEventListener("click", () => {
        const ed = document.getElementById("plgmgr-raw-editor");
        if (!ed) return;
        try {
          JSON.parse(ed.value);
        } catch (e) {
          showToast("JSON 構文エラー: " + e.message, "error");
          return;
        }
        sendServerAction("plugins_config_save", { raw: ed.value });
      });
    }

    const btnPfToggle = document.getElementById("btn-pf-toggle");
    if (btnPfToggle) {
      btnPfToggle.addEventListener("click", () => {
        const enabled = Boolean(state.system.plugins.person_follower.enabled);
        sendServerAction("person_follower_control", { cmd: enabled ? "stop" : "start" });
      });
    }
    const btnPfRelock = document.getElementById("btn-pf-relock");
    if (btnPfRelock) {
      btnPfRelock.addEventListener("click", () => {
        sendServerAction("person_follower_control", { cmd: "relock" });
      });
    }
    const btnPfSize = document.getElementById("btn-pf-size");
    if (btnPfSize) {
      btnPfSize.addEventListener("click", () => {
        state.system.plugins.pfLarge = !state.system.plugins.pfLarge;
        localStorage.setItem("mpc_nav_plugin_pf_large", state.system.plugins.pfLarge ? "true" : "false");
        updatePluginsUi();
      });
    }
    const btnPfClose = document.getElementById("btn-pf-close");
    if (btnPfClose) {
      btnPfClose.addEventListener("click", () => setPluginVisible("person_follower", false));
    }

    const btnExpToggle = document.getElementById("btn-exp-toggle");
    if (btnExpToggle) {
      btnExpToggle.addEventListener("click", () => {
        const st = (state.system.plugins.explorer && state.system.plugins.explorer.state) || "idle";
        const isActive = (st === "exploring" || st === "initializing" || st === "returning_home");
        sendServerAction("explorer_control", { cmd: isActive ? "stop" : "start" });
      });
    }
    const btnExpPause = document.getElementById("btn-exp-pause");
    if (btnExpPause) {
      btnExpPause.addEventListener("click", () => {
        sendServerAction("explorer_control", { cmd: "pause" });
      });
    }
    const btnExpHome = document.getElementById("btn-exp-home");
    if (btnExpHome) {
      btnExpHome.addEventListener("click", () => {
        sendServerAction("explorer_control", { cmd: "return_home" });
      });
    }
    const btnExpClose = document.getElementById("btn-exp-close");
    if (btnExpClose) {
      btnExpClose.addEventListener("click", () => setPluginVisible("explorer", false));
    }

    makeDraggableOverlay("plugin-person-follower", "pf-drag-bar");
    makeDraggableOverlay("plugin-explorer", "exp-drag-bar");
  })();

  window.addEventListener("resize", () => {
    const ppop = document.getElementById("popover-plugins");
    if (ppop && !ppop.classList.contains("hidden")) {
      positionPluginsPopover();
    }
  });

  // Boot
  buildViewTabs();
  buildClientButtons();
  initJskPieContainer("jsk-overlay");
  initJskPieContainer("sysmon-pies");
  if (window.innerWidth <= 800) {
    document.getElementById("controls-panel").classList.add("hidden");
    document.getElementById("hud-telemetry").classList.add("compact");
    refreshClientButtons();
  }
  syncHorizonOverlayVisibility();
  updateTwistControlUi();
  connectWebSocket();
  requestAnimationFrame(tick);
})();
