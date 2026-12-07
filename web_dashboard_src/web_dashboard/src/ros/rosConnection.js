/**
 * ROS 2 Bridge WebSocket Manager using roslibjs
 * Connects to rosbridge_server (port 9090) and manages subscriptions/publishers.
 */

import ROSLIB from 'roslib';

/** True when the dashboard itself is served over HTTPS (e.g. Vercel). */
export const pageIsSecure = () =>
  typeof window !== 'undefined' && window.location && window.location.protocol === 'https:';

/**
 * Browsers block plain ws:// from an https:// page (mixed content), so on a
 * secure page every rosbridge URL is upgraded to wss://.  rosbridge on the
 * robot must then be started with SSL (see rosbridge.launch.py use_ssl).
 */
export function normalizeRosUrl(url) {
  if (!url) return url;
  let u = String(url).trim();
  if (!/^wss?:\/\//i.test(u)) u = `ws://${u}`;
  if (pageIsSecure()) u = u.replace(/^ws:\/\//i, 'wss://');
  return u;
}

/**
 * https:// address of the rosbridge port.  With a self-signed certificate the
 * browser must visit this once and accept the warning before wss:// works.
 */
export function certTrustUrl(url) {
  try {
    const parsed = new URL(normalizeRosUrl(url).replace(/^ws/i, 'http'));
    return `https://${parsed.host}/`;
  } catch (_) {
    return null;
  }
}

class ROSConnectionManager {
  constructor() {
    this.ros = null;
    this.connected = false;
    this.connecting = false;
    this.reconnectTimer = null;
    this.reconnectAttempt = 0;
    this.callbacks = {
      connection: [],
      error: [],
      close: [],
      state: [],
      health: [],
      pose: [],
      navStatus: [],
      locations: [],
      maps: [],
      battery: [],
      map: [],
      globalCostmap: [],
      localCostmap: [],
      scan: [],
      plan: [],
      localPlan: [],
      odom: [],
      jointStates: [],
      imu: [],
      tof: [],
      hubStatus: [],
      estopButton: [],
      operationResult: [],
      voiceResponse: [],
      voiceState: [],
      voiceTranscript: [],
      cameraFeeds: [],
      joystickStatus: []
    };
    // Last /dashboard/camera/feeds listing, for components mounted later.
    this.cameraFeeds = [];

    this.topics = {};
    this.manualDisconnect = false;

    let queryUrl = null;
    if (typeof window !== 'undefined' && window.location) {
      try {
        const params = new URLSearchParams(window.location.search);
        if (params.get('ros_url')) {
          queryUrl = params.get('ros_url');
        } else if (params.get('ros_host')) {
          const port = params.get('ros_port') || '9090';
          queryUrl = `ws://${params.get('ros_host')}:${port}`;
        }
      } catch (_) {}
    }

    const savedUrl = typeof window !== 'undefined' ? localStorage.getItem('rosbridge_url') : null;
    const configuredUrl = import.meta.env.VITE_ROSBRIDGE_URL;
    const defaultHost = (typeof window !== 'undefined' && window.location.hostname) ? window.location.hostname : 'localhost';
    this.url = normalizeRosUrl(queryUrl || savedUrl || configuredUrl || `ws://${defaultHost}:9090`);
  }

  connect(customUrl = null) {
    this.manualDisconnect = false;
    if (customUrl) {
      this.url = normalizeRosUrl(customUrl);
      if (typeof window !== 'undefined') {
        localStorage.setItem('rosbridge_url', this.url);
      }
      if (this.ros) {
        try {
          this.ros.close();
        } catch (_) {}
        this.ros = null;
      }
      this.connected = false;
      this.connecting = false;
      if (this.reconnectTimer) {
        clearTimeout(this.reconnectTimer);
        this.reconnectTimer = null;
      }
    }

    if (this.ros && (this.connected || this.connecting)) {
      return;
    }

    this.connecting = true;
    try {
      this.ros = new ROSLIB.Ros({ url: this.url });

      this.ros.on('connection', () => {
        this.connected = true;
        this.connecting = false;
        this.reconnectAttempt = 0;
        if (this.reconnectTimer) {
          clearTimeout(this.reconnectTimer);
          this.reconnectTimer = null;
        }
        this._setupTopics();
        this._emit('connection');
      });

      this.ros.on('error', (error) => {
        this.connecting = false;
        this._emit('error', error);
      });

      this.ros.on('close', () => {
        this.connected = false;
        this.connecting = false;
        this._emit('close');
        this._scheduleReconnect();
      });
    } catch (err) {
      this.connecting = false;
      this._emit('error', err);
      this._scheduleReconnect();
    }
  }

  disconnect() {
    this.manualDisconnect = true;
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }

    // Clean up existing topic subscriptions
    Object.values(this.topics).forEach((t) => {
      try {
        if (t && typeof t.unsubscribe === 'function') t.unsubscribe();
      } catch (_) {}
    });
    this.topics = {};

    if (this.ros) {
      try {
        this.ros.close();
      } catch (_) {}
      this.ros = null;
    }

    this.connected = false;
    this.connecting = false;
    this._emit('close');
  }

  _scheduleReconnect() {
    if (this.manualDisconnect) return;
    if (!this.reconnectTimer) {
      // Do not hammer rosbridge while the robot is rebooting or the network
      // is unavailable.  Repeated handshakes can fill rosbridge's queues and
      // also leave stale browser subscriptions behind.
      const delays = [1000, 2000, 4000, 8000, 15000, 30000];
      const delay = delays[Math.min(this.reconnectAttempt, delays.length - 1)];
      this.reconnectAttempt += 1;
      this.reconnectTimer = setTimeout(() => {
        this.reconnectTimer = null;
        this.connect();
      }, delay);
    }
  }

  _setupTopics() {
    if (!this.ros) return;

    // Clean up existing topic subscriptions
    Object.values(this.topics).forEach((t) => {
      try {
        if (t && typeof t.unsubscribe === 'function') t.unsubscribe();
      } catch (_) {}
    });
    this.topics = {};

    // 1. System State
    this.topics.state = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/system_state',
      messageType: 'std_msgs/String'
    });
    this.topics.state.subscribe((msg) => {
      try {
        const parsed = JSON.parse(msg.data);
        this._emit('state', parsed);
      } catch (e) {
        console.warn('Failed to parse system_state', e);
      }
    });

    // 2. System Health
    this.topics.health = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/system_health',
      messageType: 'std_msgs/String'
    });
    this.topics.health.subscribe((msg) => {
      try {
        const parsed = JSON.parse(msg.data);
        this._emit('health', parsed);
      } catch (e) {
        console.warn('Failed to parse system_health', e);
      }
    });

    // 3. Robot Pose
    this.topics.pose = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/robot_pose',
      messageType: 'geometry_msgs/PoseStamped',
      // The pose publisher runs at 30 Hz. Keep the newest sample moving
      // through rosbridge instead of allowing a slow WebSocket client to
      // build up a backlog and render old robot positions.
      queue_length: 1,
      throttle_rate: 33
    });
    this.topics.pose.subscribe((msg) => {
      this._emit('pose', msg);
    });

    // 4. Navigation Status
    this.topics.navStatus = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/navigation_status',
      messageType: 'std_msgs/String'
    });
    this.topics.navStatus.subscribe((msg) => {
      try {
        const parsed = JSON.parse(msg.data);
        this._emit('navStatus', parsed);
      } catch (e) {
        console.warn('Failed to parse navigation_status', e);
      }
    });

    // 5. Locations list
    this.topics.locations = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/locations',
      messageType: 'std_msgs/String'
    });
    this.topics.locations.subscribe((msg) => {
      try {
        const parsed = JSON.parse(msg.data);
        this._emit('locations', parsed);
      } catch (e) {
        console.warn('Failed to parse locations', e);
      }
    });

    // 6. Available Maps
    this.topics.maps = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/maps',
      messageType: 'std_msgs/String'
    });
    this.topics.maps.subscribe((msg) => {
      try {
        const parsed = JSON.parse(msg.data);
        this._emit('maps', parsed);
      } catch (e) {
        console.warn('Failed to parse maps', e);
      }
    });

    // 7. Battery State
    this.topics.battery = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/battery_state',
      messageType: 'sensor_msgs/BatteryState'
    });
    this.topics.battery.subscribe((msg) => {
      this._emit('battery', msg);
    });

    // 8. Map (OccupancyGrid)
    this.topics.map = new ROSLIB.Topic({
      ros: this.ros,
      name: '/map',
      messageType: 'nav_msgs/OccupancyGrid',
      compression: 'cbor',
      throttle_rate: 10000,
      queue_length: 1
    });
    this.topics.map.subscribe((msg) => {
      this._emit('map', msg);
    });

    // Nav2 costmaps. These are separate OccupancyGrids and must be
    // subscribed to explicitly; they are not included in /map.
    const subscribeGrid = (key, name, event) => {
      this.topics[key] = new ROSLIB.Topic({
        ros: this.ros,
        name,
        messageType: 'nav_msgs/OccupancyGrid',
        compression: 'cbor',
        throttle_rate: 5000,
        queue_length: 1
      });
      this.topics[key].subscribe((msg) => this._emit(event, msg));
    };
    subscribeGrid('globalCostmap', '/global_costmap/costmap', 'globalCostmap');
    subscribeGrid('localCostmap', '/local_costmap/costmap', 'localCostmap');

    // 9. LaserScan
    this.topics.scan = new ROSLIB.Topic({
      ros: this.ros,
      name: '/scan',
      messageType: 'sensor_msgs/LaserScan',
      compression: 'cbor',
      // Keep at most one current scan in flight.  A 500 ms throttle makes
      // the laser overlay visibly lag behind the robot while driving.
      throttle_rate: 100,
      queue_length: 1 // drop stale scans instead of buffering them
    });
    this.topics.scan.subscribe((msg) => {
      this._emit('scan', msg);
    });

    // 10. Nav2 Global Path
    const subscribePath = (key, name, event) => {
      this.topics[key] = new ROSLIB.Topic({
        ros: this.ros,
        name,
        messageType: 'nav_msgs/Path',
        throttle_rate: 2000,
        queue_length: 1
      });
      this.topics[key].subscribe((msg) => this._emit(event, msg));
    };
    // Humble exposes these standard topics. Avoid subscribing to duplicate
    // namespaced aliases: they carry the same paths and can saturate
    // rosbridge when costmaps and scans are active too.
    subscribePath('plan', '/plan', 'plan');

    // DWB's commanded trajectory/local plan is useful feedback while the
    // global planner path is being followed.
    subscribePath('localPlan', '/local_plan', 'localPlan');

    // 11. Odometry (for current linear/angular speed)
    this.topics.odom = new ROSLIB.Topic({
      ros: this.ros,
      name: '/odom',
      messageType: 'nav_msgs/Odometry',
      compression: 'cbor',
      // Odometry is the fast live-motion fallback while AMCL/SLAM is not
      // active. One second makes the robot marker visibly jump during drive.
      throttle_rate: 50,
      queue_length: 1
    });
    this.topics.odom.subscribe((msg) => this._emit('odom', msg));

    // 11b. Wheel encoder feedback from the ZLAC8015D (ros2_control
    // joint_state_broadcaster): measured position (rad) and velocity (rad/s)
    // of left_joint / right_joint. Positive velocity rolls the wheel forward.
    this.topics.jointStates = new ROSLIB.Topic({
      ros: this.ros,
      name: '/joint_states',
      messageType: 'sensor_msgs/JointState',
      compression: 'cbor',
      throttle_rate: 100,
      queue_length: 1
    });
    this.topics.jointStates.subscribe((msg) => this._emit('jointStates', msg));

    // 11c. Arduino Nano sensor hub (sensor_hub_node): IMU, 4 x ToF,
    // hardware E-stop button and hub status. All idle without the hub.
    this.topics.imu = new ROSLIB.Topic({
      ros: this.ros,
      name: '/imu/data_raw',
      messageType: 'sensor_msgs/Imu',
      compression: 'cbor',
      throttle_rate: 100,
      queue_length: 1
    });
    this.topics.imu.subscribe((msg) => this._emit('imu', msg));
    ['front', 'rear', 'left', 'right'].forEach((dir) => {
      const key = `tof_${dir}`;
      this.topics[key] = new ROSLIB.Topic({
        ros: this.ros,
        name: `/tof/${dir}`,
        messageType: 'sensor_msgs/Range',
        throttle_rate: 100,
        queue_length: 1
      });
      this.topics[key].subscribe((msg) => this._emit('tof', { dir, msg }));
    });
    this.topics.hubStatus = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/sensor_hub/status',
      messageType: 'std_msgs/String',
      throttle_rate: 500,
      queue_length: 1
    });
    this.topics.hubStatus.subscribe((msg) => {
      try {
        this._emit('hubStatus', JSON.parse(msg.data));
      } catch (e) {
        console.warn('Failed to parse sensor hub status', e);
      }
    });
    this.topics.estopButton = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/estop_button',
      messageType: 'std_msgs/Bool'
    });
    this.topics.estopButton.subscribe((msg) => this._emit('estopButton', !!msg.data));
    // 12. Map Operation Result
    this.topics.operationResult = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/map_operation_result',
      messageType: 'std_msgs/String'
    });
    this.topics.operationResult.subscribe((msg) => {
      try {
        const parsed = JSON.parse(msg.data);
        this._emit('operationResult', parsed);
      } catch (e) {
        console.warn('Failed to parse map_operation_result', e);
      }
    });

    // 13. Voice command node (optimus_voice): spoken replies, state, transcript
    const subscribeString = (key, name, event) => {
      this.topics[key] = new ROSLIB.Topic({ ros: this.ros, name, messageType: 'std_msgs/String' });
      this.topics[key].subscribe((msg) => this._emit(event, msg.data));
    };
    subscribeString('voiceResponse', '/optimus/voice/response', 'voiceResponse');
    subscribeString('voiceState', '/optimus/voice/state', 'voiceState');
    subscribeString('voiceTranscript', '/optimus/voice/transcript', 'voiceTranscript');

    // 13b. External gamepad gate (joystick_gate_node): enabled / connected
    this.topics.joystickStatus = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/joystick/status',
      messageType: 'std_msgs/String'
    });
    this.topics.joystickStatus.subscribe((msg) => {
      try {
        this._emit('joystickStatus', JSON.parse(msg.data));
      } catch (e) {
        console.warn('Failed to parse joystick status', e);
      }
    });

    // 14. Dashboard camera feeds (camera_stream_node). Only the listing is
    // subscribed here; the images themselves are subscribed on demand by
    // subscribeCamera() so nothing is streamed while no one is watching.
    this.topics.cameraFeeds = new ROSLIB.Topic({
      ros: this.ros,
      name: '/dashboard/camera/feeds',
      messageType: 'std_msgs/String',
      throttle_rate: 2000,
      queue_length: 1
    });
    this.topics.cameraFeeds.subscribe((msg) => {
      try {
        const parsed = JSON.parse(msg.data);
        this.cameraFeeds = Array.isArray(parsed) ? parsed : [];
        this._emit('cameraFeeds', this.cameraFeeds);
      } catch (e) {
        console.warn('Failed to parse camera feeds', e);
      }
    });

    // Publishers
    this.topics.voiceCommand = new ROSLIB.Topic({
      ros: this.ros,
      name: '/optimus/voice/text_command',
      messageType: 'std_msgs/String'
    });
    this.topics.voiceCommand.advertise();

    this.topics.cmdVel = new ROSLIB.Topic({
      ros: this.ros,
      name: '/cmd_vel',
      messageType: 'geometry_msgs/Twist',
      queue_length: 1
    });
    // Advertise explicitly so rosbridge registers the teleoperation publisher
    // as soon as the dashboard connects, before the first button press.
    this.topics.cmdVel.advertise();

    this.topics.command = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/command',
      messageType: 'std_msgs/String'
    });
    this.topics.command.advertise();

    this.topics.locationCommand = new ROSLIB.Topic({
      ros: this.ros,
      name: '/amr/location_command',
      messageType: 'std_msgs/String'
    });
    this.topics.locationCommand.advertise();

    this.topics.goalPose = new ROSLIB.Topic({
      ros: this.ros,
      name: '/goal_pose',
      messageType: 'geometry_msgs/PoseStamped'
    });
    this.topics.goalPose.advertise();

    this.topics.initialPose = new ROSLIB.Topic({
      ros: this.ros,
      name: '/initialpose',
      messageType: 'geometry_msgs/PoseWithCovarianceStamped'
    });
    this.topics.initialPose.advertise();
  }

  /**
   * Subscribe to one dashboard camera feed (JPEG over rosbridge).
   * cb receives a data: URL per frame. Returns an unsubscribe function.
   */
  subscribeCamera(feedName, cb, throttleMs = 100) {
    if (!this.ros || !this.connected) return () => {};
    const topic = new ROSLIB.Topic({
      ros: this.ros,
      name: `/dashboard/camera/${feedName}/compressed`,
      messageType: 'sensor_msgs/CompressedImage',
      throttle_rate: throttleMs,
      queue_length: 1
    });
    const handler = (msg) => {
      if (!msg || !msg.data) return;
      const type = (msg.format || '').includes('png') ? 'png' : 'jpeg';
      cb(`data:image/${type};base64,${msg.data}`);
    };
    topic.subscribe(handler);
    return () => {
      try {
        topic.unsubscribe(handler);
      } catch (_) {}
    };
  }

  /**
   * Hospital detector results (hospital_detector_node). cb receives
   * {counts, detections}. Returns an unsubscribe function.
   */
  subscribeDetections(cb) {
    if (!this.ros || !this.connected) return () => {};
    const topic = new ROSLIB.Topic({
      ros: this.ros,
      name: '/camera/hospital_detections',
      messageType: 'std_msgs/String',
      throttle_rate: 200,
      queue_length: 1
    });
    const handler = (msg) => {
      try {
        cb(JSON.parse(msg.data));
      } catch (e) {
        console.warn('Failed to parse hospital detections', e);
      }
    };
    topic.subscribe(handler);
    return () => {
      try {
        topic.unsubscribe(handler);
      } catch (_) {}
    };
  }

  // Event Subscription
  on(event, cb) {
    if (this.callbacks[event]) {
      this.callbacks[event].push(cb);
    }
  }

  off(event, cb) {
    if (this.callbacks[event]) {
      this.callbacks[event] = this.callbacks[event].filter(fn => fn !== cb);
    }
  }

  _emit(event, data) {
    if (this.callbacks[event]) {
      this.callbacks[event].forEach(cb => {
        try {
          cb(data);
        } catch (e) {
          console.error(`Error in event listener for ${event}:`, e);
        }
      });
    }
  }

  // Velocity Publisher
  sendVelocity(linearX, angularZ) {
    if (!this.connected || !this.topics.cmdVel) return;
    const twist = new ROSLIB.Message({
      linear: { x: Number(linearX) || 0.0, y: 0.0, z: 0.0 },
      angular: { x: 0.0, y: 0.0, z: Number(angularZ) || 0.0 }
    });
    this.topics.cmdVel.publish(twist);
  }

  // System & Mode Control Commands
  sendCommand(payload) {
    if (!this.connected || !this.topics.command) return;
    const msg = new ROSLIB.Message({
      data: JSON.stringify(payload)
    });
    this.topics.command.publish(msg);
  }

  // Voice command (text after the "Optimus" wake word) for the optimus_voice node
  sendVoiceCommand(text) {
    const command = String(text || '').trim();
    if (!command || !this.connected || !this.topics.voiceCommand) return false;
    this.topics.voiceCommand.publish(new ROSLIB.Message({ data: command }));
    return true;
  }

  // Names of the ROS nodes currently running (via rosapi, which
  // rosbridge.launch.py starts), or null if they cannot be listed.
  getNodeNames() {
    return new Promise((resolve) => {
      if (!this.connected || !this.ros) return resolve(null);
      const timer = setTimeout(() => resolve(null), 3000);
      this.ros.getNodes(
        (nodes) => {
          clearTimeout(timer);
          resolve(Array.isArray(nodes) ? nodes : []);
        },
        () => {
          clearTimeout(timer);
          resolve(null);
        }
      );
    });
  }

  // Resolves true/false depending on whether the optimus_voice node is running, or null if unknown.
  async isVoiceNodeOnline() {
    const nodes = await this.getNodeNames();
    if (nodes === null) return null;
    return nodes.some((n) => n === '/optimus_voice' || n.endsWith('/optimus_voice'));
  }

  // Location Management Commands
  sendLocationCommand(payload) {
    if (!this.connected || !this.topics.locationCommand) return;
    const msg = new ROSLIB.Message({
      data: JSON.stringify(payload)
    });
    this.topics.locationCommand.publish(msg);
  }

  // Send Navigation Goal to /goal_pose or Nav2
  sendGoal(x, y, yaw = 0.0, frameId = 'map') {
    if (!this.connected || !this.topics.goalPose) return;
    const cy = Math.cos(yaw * 0.5);
    const sy = Math.sin(yaw * 0.5);

    const goal = new ROSLIB.Message({
      header: {
        stamp: { sec: 0, nanosec: 0 },
        frame_id: frameId
      },
      pose: {
        position: { x: Number(x), y: Number(y), z: 0.0 },
        orientation: { x: 0.0, y: 0.0, z: sy, w: cy }
      }
    });
    this.topics.goalPose.publish(goal);
  }

  // Service call helper
  callService(serviceName, serviceType, requestData = {}) {
    return new Promise((resolve, reject) => {
      if (!this.connected || !this.ros) {
        return reject(new Error('ROS is not connected'));
      }
      const client = new ROSLIB.Service({
        ros: this.ros,
        name: serviceName,
        serviceType: serviceType
      });
      const request = new ROSLIB.ServiceRequest(requestData);
      let settled = false;
      const timeout = setTimeout(() => {
        if (settled) return;
        settled = true;
        reject(new Error(`ROS service timeout: ${serviceName}`));
      }, 3000);
      client.callService(request, (result) => {
        if (settled) return;
        settled = true;
        clearTimeout(timeout);
        resolve(result);
      }, (error) => {
        if (settled) return;
        settled = true;
        clearTimeout(timeout);
        reject(error);
      });
    });
  }

  // Set Autonomy Mode (via typed optimus_bot/srv/SetMode service or topic fallback)
  async setMode(mode, mapName = '') {
    try {
      return await this.callService('/amr/set_mode', 'optimus_bot/srv/SetMode', {
        mode: String(mode).toUpperCase(),
        map_name: String(mapName || '')
      });
    } catch (err) {
      console.warn('set_mode service call fallback to topic:', err);
      this.sendCommand({ action: 'set_mode', mode, map_name: mapName });
      return { success: true, message: `Mode '${mode}' dispatched via topic` };
    }
  }

  // Map Operations (save_map, serialize_pose_graph, resume_mapping, deserialize_pose_graph)
  async mapOperation(operation, mapName = '') {
    try {
      return await this.callService('/amr/map_operation', 'optimus_bot/srv/MapOperation', {
        operation: String(operation),
        map_name: String(mapName || '')
      });
    } catch (err) {
      console.warn('map_operation service call fallback to topic:', err);
      this.sendCommand({ action: operation, map_name: mapName });
      return { success: true, message: `Operation '${operation}' dispatched via topic` };
    }
  }

  // Navigate to Pose (via typed service with topic fallback)
  async navigateToPose(x, y, yaw = 0.0) {
    const numX = Number(x) || 0.0;
    const numY = Number(y) || 0.0;
    const numYaw = Number(yaw) || 0.0;

    // Fire-and-forget JSON command: the location manager dispatches it to
    // Nav2 asynchronously and reports progress on /amr/navigation_status.
    // Do NOT publish /goal_pose as well: Nav2's bt_navigator subscribes to
    // /goal_pose itself, so that would send a second, competing goal.
    this.sendCommand({ action: 'navigate_to_pose', x: numX, y: numY, yaw: numYaw });
    return { success: true, message: `Goal dispatched to (${numX.toFixed(2)}, ${numY.toFixed(2)})` };
  }

  // Set AMCL Initial Pose Estimate (via typed service, /initialpose topic, and fallback)
  async setInitialPose(x, y, yaw = 0.0, frameId = 'map') {
    const numX = Number(x) || 0.0;
    const numY = Number(y) || 0.0;
    const numYaw = Number(yaw) || 0.0;

    try {
      return await this.callService('/amr/set_initial_pose', 'optimus_bot/srv/SetInitialPose', {
        x: numX,
        y: numY,
        yaw: numYaw
      });
    } catch (err) {
      console.warn('set_initial_pose service call fallback:', err);
      // The service is the authoritative path. Only publish the fallback
      // topic when the service is unavailable or times out.
      if (this.connected && this.topics.initialPose) {
        const cy = Math.cos(numYaw * 0.5);
        const sy = Math.sin(numYaw * 0.5);
        const cov = new Array(36).fill(0);
        cov[0] = 0.25;
        cov[7] = 0.25;
        cov[35] = 0.068;
        this.topics.initialPose.publish(new ROSLIB.Message({
          header: { stamp: { sec: 0, nanosec: 0 }, frame_id: frameId },
          pose: {
            pose: {
              position: { x: numX, y: numY, z: 0.0 },
              orientation: { x: 0.0, y: 0.0, z: sy, w: cy }
            },
            covariance: cov
          }
        }));
      }
      this.sendCommand({ action: 'set_initial_pose', x: numX, y: numY, yaw: numYaw });
      return { success: true, message: `Initial pose set to (${numX.toFixed(2)}, ${numY.toFixed(2)})` };
    }
  }

  // Cancel Active Nav2 Goal
  async cancelNavigation() {
    try {
      return await this.callService('/amr/cancel_navigation', 'std_srvs/srv/Trigger', {});
    } catch (err) {
      this.sendCommand({ action: 'cancel_navigation' });
      return { success: true, message: 'Cancel requested via topic' };
    }
  }

  // Enable / disable the robot-side external gamepad (joystick_gate_node).
  // No topic fallback: if the gate is not running the toggle must fail.
  async setExternalJoystick(enabled) {
    return this.callService('/amr/joystick/enable', 'std_srvs/srv/SetBool', {
      data: Boolean(enabled)
    });
  }

  // Emergency Stop Safety Protocol
  async emergencyStop() {
    this.sendVelocity(0.0, 0.0);
    try {
      return await this.callService('/amr/emergency_stop', 'std_srvs/srv/Trigger', {});
    } catch (err) {
      this.sendCommand({ action: 'emergency_stop' });
      return { success: true, message: 'Emergency stop requested via topic' };
    }
  }

  // Reset Emergency Stop
  async resetEmergencyStop() {
    try {
      return await this.callService('/amr/reset_emergency_stop', 'std_srvs/srv/Trigger', {});
    } catch (err) {
      this.sendCommand({ action: 'reset_emergency_stop' });
      return { success: true, message: 'Reset emergency stop requested via topic' };
    }
  }

  // System Reset
  async systemReset() {
    try {
      return await this.callService('/amr/system_reset', 'std_srvs/srv/Trigger', {});
    } catch (err) {
      this.sendCommand({ action: 'system_reset' });
      return { success: true, message: 'System reset requested via topic' };
    }
  }
}

export const rosConnection = new ROSConnectionManager();
export default rosConnection;
