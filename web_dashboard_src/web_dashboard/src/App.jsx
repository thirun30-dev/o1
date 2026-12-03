import React, { useCallback, useEffect, useRef, useState } from 'react';
import { useRos } from './hooks/useRos';
import { useSensorTelemetry } from './hooks/useSensorTelemetry';
import Header from './components/Header';
import ScrollingTicker from './components/ScrollingTicker';
import WaypointScrollBar from './components/WaypointScrollBar';
import RobotStatus from './components/RobotStatus';
import SensorStatus from './components/SensorStatus';
import LiveSensors from './components/LiveSensors';
import NavStatusBar from './components/NavStatusBar';
import OptimusHero from './components/OptimusHero';
import ModeSelector from './components/ModeSelector';
import MapViewer from './components/MapViewer';
import LocationManager from './components/LocationManager';
import MapManager from './components/MapManager';
import Teleop from './components/Teleop';
import CameraView from './components/CameraView';
import WarehouseSopModal from './components/WarehouseSopModal';
import VoiceCommandModal from './components/VoiceCommandModal';

// Professional Dashboard Templates
import MissionDispatcherTemplate from './components/templates/MissionDispatcherTemplate';
import AnalyticsTemplate from './components/templates/AnalyticsTemplate';
import DiagnosticsTemplate from './components/templates/DiagnosticsTemplate';
import CamerasTemplate from './components/templates/CamerasTemplate';

import { 
  Gamepad2, MapPin, Layers, Activity, Sparkles, CheckCircle2, ChevronRight, Cpu,
  LayoutDashboard, Navigation as NavIcon, Radio, AlertOctagon, ShieldAlert, Terminal, Mic, Camera,
  Map as MapIcon, Bot
} from 'lucide-react';

export default function App() {
  const [showSopModal, setShowSopModal] = useState(false);
  const [showVoice, setShowVoice] = useState(false);
  // Incremented by the Ctrl + , shortcut; tells the voice panel to start listening.
  const [voiceListenRequest, setVoiceListenRequest] = useState(0);

  const openVoice = useCallback((listen = false) => {
    setShowVoice(true);
    if (listen) setVoiceListenRequest((n) => n + 1);
  }, []);
  const closeVoice = useCallback(() => setShowVoice(false), []);
  const showVoiceRef = useRef(false);
  useEffect(() => {
    showVoiceRef.current = showVoice;
  }, [showVoice]);

  // Ctrl + , : open the voice panel and listen for one command; press again to close.
  useEffect(() => {
    const onKeyDown = (e) => {
      const isComma = e.key === ',' || e.code === 'Comma';
      if (!isComma || !e.ctrlKey || e.altKey || e.shiftKey || e.metaKey || e.repeat) return;
      e.preventDefault();
      if (showVoiceRef.current) closeVoice();
      else openVoice(true);
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [openVoice, closeVoice]);
  const {
    connected,
    systemState,
    systemHealth,
    robotPose,
    navStatus,
    locations,
    maps,
    battery,
    mapData,
    globalCostmap,
    localCostmap,
    laserScan,
    globalPath,
    localPath,
    velocity,
    operationResult,
    notice,
    setNotice,
    sendCommand,
    sendLocationCommand,
    sendGoal,
    sendVelocity,
    joystickStatus,
    setExternalJoystick,
    setMode,
    mapOperation,
    saveMap,
    serializePoseGraph,
    resumeMapping,
    setInitialPose,
    cancelNavigation,
    emergencyStop,
    resetEmergencyStop,
    systemReset,
    rosUrl,
    connectRos,
    disconnectRos
  } = useRos();
  const sensorTelemetry = useSensorTelemetry(connected);

  // Active top-level view: operator cockpit, missions, or diagnostics.
  const [activeTemplate, setActiveTemplate] = useState('COCKPIT');

  // Map screen tool tab: 'MAPS' | 'LOCATIONS' | 'TELEOP' | 'CAMERA'
  const [controlTab, setControlTab] = useState('MAPS');

  const handleEmergencyStop = () => {
    emergencyStop();
  };

  const handleResetEmergencyStop = () => {
    resetEmergencyStop();
  };

  const handleSaveMap = (name) => {
    saveMap(name);
  };

  const handleLoadMap = (name) => {
    setMode('LOCALIZATION', name);
  };

  const handleSaveLocation = (payload) => {
    sendLocationCommand(payload);
  };

  const handleDeleteLocation = (name) => {
    sendLocationCommand({ action: 'delete_location', name });
  };

  const handleClearAllLocations = () => {
    sendLocationCommand({ action: 'clear_all_locations' });
  };

  const handleNavigateToLocation = (name) => {
    sendLocationCommand({ action: 'navigate_to_location', name });
  };

  const handleQuickAddPose = () => {
    const name = prompt(
      `Save current position as waypoint (${Number(robotPose.x).toFixed(2)}, ${Number(robotPose.y).toFixed(2)}):`,
      `Waypoint ${locations.length + 1}`
    );
    if (name) {
      sendLocationCommand({
        action: 'save_location',
        name,
        type: 'shelf',
        use_current_pose: true,
        x: robotPose.x,
        y: robotPose.y,
        yaw: robotPose.yaw,
        map: systemState?.active_map || 'warehouse_main'
      });
    }
  };

  return (
    <div className="min-h-screen flex flex-col bg-ambient-pattern text-slate-50 selection:bg-orange-500 selection:text-white">
      {/* Drifting red / blue light behind the console */}
      <div className="oc-backdrop" aria-hidden="true" />

      {/* 1. Global Navigation Header with Template Switcher */}
      <Header
        connected={connected}
        systemState={systemState}
        rosUrl={rosUrl}
        onConnectRos={connectRos}
        onDisconnectRos={disconnectRos}
        onEmergencyStop={handleEmergencyStop}
        onResetEmergencyStop={handleResetEmergencyStop}
        activeTemplate={activeTemplate}
        onSelectTemplate={setActiveTemplate}
        onOpenSop={() => setShowSopModal(true)}
        onOpenVoice={() => openVoice(false)}
        voiceOpen={showVoice}
      />

      {/* Real-time Telemetry Marquee Ticker */}
      <ScrollingTicker
        systemState={systemState}
        robotPose={robotPose}
        velocity={velocity}
        battery={battery}
        navStatus={navStatus}
        connected={connected}
        telemetry={sensorTelemetry}
        onItemClick={(id) => {
          if (id === 'sensors') setActiveTemplate('DIAGNOSTICS');
          if (id === 'wheels' || id === 'battery') setActiveTemplate('ROBOT');
          if (id === 'nav') { setActiveTemplate('COCKPIT'); setControlTab('LOCATIONS'); }
          if (id === 'speed') { setActiveTemplate('COCKPIT'); setControlTab('TELEOP'); }
        }}
      />

      {/* Dynamic Backend / ROS Bridge Notification Notice */}
      {notice && (
        <div className={`px-4 py-2 border-b text-xs font-mono font-bold flex items-center justify-between gap-2 shadow-xs transition-all ${
          operationResult && !operationResult.success 
            ? 'bg-red-950/90 text-red-200 border-red-700'
            : 'bg-slate-900 text-orange-400 border-slate-800'
        }`}>
          <div className="flex items-center gap-2">
            <span className="h-2 w-2 rounded-full bg-orange-500 animate-ping"></span>
            <span>{notice}</span>
          </div>
          <button 
            onClick={() => setNotice('')}
            className="text-slate-400 hover:text-white px-2 py-0.5 rounded cursor-pointer"
          >
            ✕
          </button>
        </div>
      )}

      {/* Main Operational Viewport */}
      <main className="relative z-[1] flex-1 p-3 sm:p-4 md:p-5 flex flex-col gap-3 sm:gap-4 max-w-[1920px] w-full mx-auto overflow-x-hidden pb-24 xl:pb-6">
        {/* TEMPLATE 1: OPERATIONS COCKPIT */}
        {activeTemplate === 'COCKPIT' && (
          <div className="flex flex-col gap-3.5 flex-1">
            {/* Operating picture: mode, Nav2 goal, pose, speed, ToF, battery, HW stop */}
            <NavStatusBar
              connected={connected}
              systemState={systemState}
              navStatus={navStatus}
              robotPose={robotPose}
              velocity={velocity}
              battery={battery}
              telemetry={sensorTelemetry}
              onCancelNavigation={cancelNavigation}
            />

            {/* Mapping & navigation workspace: map (left) + modes and tools (right) */}
            <div className="grid grid-cols-1 lg:grid-cols-12 gap-3.5 items-stretch oc-rise" style={{ '--d': '80ms' }}>
              <div className="lg:col-span-8 flex flex-col gap-3.5 min-w-0">
                <div className="flex flex-col h-[62vh] min-h-[420px] lg:h-[calc(100vh-260px)] lg:min-h-[600px]">
                  <MapViewer
                    mapData={mapData}
                    robotPose={robotPose}
                    laserScan={laserScan}
                    globalPath={globalPath}
                    localPath={localPath}
                    globalCostmap={globalCostmap}
                    localCostmap={localCostmap}
                    locations={locations}
                    tofReadings={connected ? sensorTelemetry.tof : null}
                    onSendGoal={(x, y, yaw) => sendGoal(x, y, yaw, 'map')}
                    onSetInitialPose={(x, y, yaw) => setInitialPose(x, y, yaw)}
                    onResetMap={() => sendCommand({ action: 'reset_mapping' })}
                    canResetMap={connected && systemState?.state === 'MAPPING'}
                    onSaveLocationAtPose={(x, y, yaw) => {
                      const name = prompt(
                        `Enter Waypoint Name for coordinates (${x.toFixed(2)}, ${y.toFixed(2)}):`,
                        `Waypoint ${locations.length + 1}`
                      );
                      if (name) {
                        sendLocationCommand({
                          action: 'save_location',
                          name,
                          type: 'shelf',
                          use_current_pose: false,
                          x,
                          y,
                          yaw,
                          map: systemState?.active_map || 'warehouse_main'
                        });
                      }
                    }}
                  />
                </div>

                {/* Quick waypoints under the map */}
                <WaypointScrollBar
                  locations={locations}
                  robotPose={robotPose}
                  onNavigateToLocation={handleNavigateToLocation}
                  onQuickAdd={handleQuickAddPose}
                />
              </div>

              {/* Right column: autonomy modes + mapping / navigation tools */}
              <div className="lg:col-span-4 flex flex-col gap-3.5 min-w-0">
                <ModeSelector
                  systemState={systemState}
                  onCommand={sendCommand}
                  activeMap={systemState?.active_map}
                  compact
                />

                <div className="flex-1 flex flex-col clay-card overflow-hidden min-h-[440px]">
                  <div className="flex items-center bg-slate-950 border-b border-slate-800 p-1.5 gap-1.5 overflow-x-auto no-scrollbar" role="tablist">
                    {[
                      { id: 'MAPS', label: 'MAPS', icon: Layers },
                      { id: 'LOCATIONS', label: `POIS (${locations.length})`, icon: MapPin },
                      { id: 'TELEOP', label: 'DRIVE', icon: Gamepad2 },
                      { id: 'CAMERA', label: 'CAMERA', icon: Camera },
                    ].map(({ id, label, icon: Icon }) => (
                      <button
                        key={id}
                        role="tab"
                        aria-selected={controlTab === id}
                        onClick={() => setControlTab(id)}
                        className={`flex-1 py-2 px-2 rounded-xl text-[11px] sm:text-xs font-mono font-extrabold flex items-center justify-center gap-1.5 transition-all cursor-pointer whitespace-nowrap ${
                          controlTab === id
                            ? 'bg-gradient-to-r from-orange-500 to-orange-600 text-white shadow-xs font-black'
                            : 'text-slate-400 hover:text-white hover:bg-slate-800/80'
                        }`}
                      >
                        <Icon className="w-3.5 h-3.5 shrink-0" />
                        <span>{label}</span>
                      </button>
                    ))}
                  </div>

                  <div className="flex-1 p-3.5 overflow-y-auto smooth-scroll">
                    {controlTab === 'MAPS' && (
                      <MapManager
                        maps={maps}
                        activeMap={systemState?.active_map}
                        onSaveMap={handleSaveMap}
                        onSerializePoseGraph={serializePoseGraph}
                        onResumeMapping={resumeMapping}
                        onLoadMap={handleLoadMap}
                        operationResult={operationResult}
                      />
                    )}

                    {controlTab === 'LOCATIONS' && (
                      <LocationManager
                        locations={locations}
                        robotPose={robotPose}
                        activeMap={systemState?.active_map}
                        onSaveLocation={handleSaveLocation}
                        onDeleteLocation={handleDeleteLocation}
                        onNavigateToLocation={handleNavigateToLocation}
                        onClearAllLocations={handleClearAllLocations}
                      />
                    )}

                    {controlTab === 'TELEOP' && (
                      <Teleop
                        connected={connected}
                        isEmergencyStop={systemState?.is_emergency_stop}
                        onSendVelocity={sendVelocity}
                        joystickStatus={joystickStatus}
                        onSetExternalJoystick={setExternalJoystick}
                        velocity={velocity}
                        battery={battery}
                        laserScan={laserScan}
                        robotPose={robotPose}
                      />
                    )}

                    {controlTab === 'CAMERA' && (
                      <CameraView connected={connected} />
                    )}
                  </div>
                </div>
              </div>
            </div>
          </div>
        )}

        {/* ROBOT & SENSORS: 3D robot, live sensor readings, telemetry, health */}
        {activeTemplate === 'ROBOT' && (
          <div className="flex flex-col gap-3.5 flex-1">
            <OptimusHero
              connected={connected}
              systemState={systemState}
              robotPose={robotPose}
              velocity={velocity}
              laserScan={laserScan}
              telemetry={sensorTelemetry}
              battery={battery}
            />

            <div className="oc-rise" style={{ '--d': '80ms' }}>
              <LiveSensors
                connected={connected}
                laserScan={laserScan}
                velocity={velocity}
                battery={battery}
                telemetry={sensorTelemetry}
              />
            </div>

            <div className="grid grid-cols-1 xl:grid-cols-12 gap-3.5 oc-rise" style={{ '--d': '160ms' }}>
              <div className="xl:col-span-7">
                <RobotStatus
                  robotPose={robotPose}
                  velocity={velocity}
                  battery={battery}
                  navStatus={navStatus}
                />
              </div>
              <div className="xl:col-span-5 clay-card p-3.5">
                <SensorStatus
                  systemHealth={systemHealth}
                  systemState={systemState}
                  battery={battery}
                  connected={connected}
                  velocity={velocity}
                />
              </div>
            </div>
          </div>
        )}

        {/* TEMPLATE 2: MISSION DISPATCHER */}
        {activeTemplate === 'DISPATCHER' && (
          <MissionDispatcherTemplate
            locations={locations}
            robotPose={robotPose}
            mapData={mapData}
            laserScan={laserScan}
            globalPath={globalPath}
            localPath={localPath}
            globalCostmap={globalCostmap}
            localCostmap={localCostmap}
            navStatus={navStatus}
            systemState={systemState}
            onSendGoal={(x, y, yaw) => sendGoal(x, y, yaw, 'map')}
            onCancelNavigation={cancelNavigation}
            onSetInitialPose={(x, y, yaw) => setInitialPose(x, y, yaw)}
            onNavigateToLocation={handleNavigateToLocation}
            onSaveLocationAtPose={(x, y, yaw) => {
              const name = prompt(`Enter waypoint name for (${x.toFixed(2)}, ${y.toFixed(2)}):`, `Waypoint ${locations.length + 1}`);
              if (name) {
                sendLocationCommand({
                  action: 'save_location',
                  name,
                  type: 'shelf',
                  use_current_pose: false,
                  x,
                  y,
                  yaw,
                  map: systemState?.active_map || 'warehouse_main'
                });
              }
            }}
          />
        )}

        {/* TEMPLATE: CAMERAS (all feeds, grid or focus) */}
        {activeTemplate === 'CAMERAS' && (
          <CamerasTemplate
            connected={connected}
            velocity={velocity}
            navStatus={navStatus}
          />
        )}

        {/* TEMPLATE 3: LOGS & TELEMETRY ANALYTICS */}
        {/* TEMPLATE: HARDWARE DIAGNOSTICS (robot specification + live health) */}
        {activeTemplate === 'DIAGNOSTICS' && (
          <DiagnosticsTemplate
            laserScan={laserScan}
            robotPose={robotPose}
            velocity={velocity}
            battery={battery}
            systemHealth={systemHealth}
            systemState={systemState}
            connected={connected}
            telemetry={sensorTelemetry}
          />
        )}

        {/* Kept mounted (hidden when inactive) so session stats and the event log keep recording. */}
        <div className={activeTemplate === 'ANALYTICS' ? 'contents' : 'hidden'}>
          <AnalyticsTemplate
            systemState={systemState}
            systemHealth={systemHealth}
            robotPose={robotPose}
            velocity={velocity}
            battery={battery}
            navStatus={navStatus}
            connected={connected}
          />
        </div>

      </main>

      {/* Mobile Fixed Bottom Navigation Bar (Glassmorphic) */}
      <nav className="xl:hidden fixed bottom-0 inset-x-0 bg-slate-950/95 backdrop-blur-xl border-t border-slate-800 z-50 px-2 py-2 flex items-center justify-between shadow-2xl text-xs font-mono">
        {[
          { id: 'COCKPIT', label: 'Map', icon: MapIcon },
          { id: 'ROBOT', label: 'Robot', icon: Bot },
        ].map(({ id, label, icon: Icon }) => (
          <button
            key={id}
            onClick={() => setActiveTemplate(id)}
            className={`flex flex-col items-center gap-0.5 py-1 px-2 rounded-xl transition-all cursor-pointer ${
              activeTemplate === id ? 'text-orange-400 font-extrabold bg-slate-900 border border-orange-500/40 shadow-xs' : 'text-slate-400 hover:text-white'
            }`}
          >
            <Icon className="w-4 h-4" />
            <span className="text-[10px]">{label}</span>
          </button>
        ))}

        <button
          onClick={() => setActiveTemplate('DISPATCHER')}
          className={`flex flex-col items-center gap-0.5 py-1 px-2 rounded-xl transition-all cursor-pointer ${
            activeTemplate === 'DISPATCHER' ? 'text-orange-400 font-extrabold bg-slate-900 border border-orange-500/40 shadow-xs' : 'text-slate-400 hover:text-white'
          }`}
        >
          <NavIcon className="w-4 h-4" />
          <span className="text-[10px]">Dispatch</span>
        </button>

        <button
          onClick={() => setActiveTemplate('CAMERAS')}
          className={`flex flex-col items-center gap-0.5 py-1 px-2 rounded-xl transition-all cursor-pointer ${
            activeTemplate === 'CAMERAS' ? 'text-orange-400 font-extrabold bg-slate-900 border border-orange-500/40 shadow-xs' : 'text-slate-400 hover:text-white'
          }`}
        >
          <Camera className="w-4 h-4" />
          <span className="text-[10px]">Cameras</span>
        </button>

        <button
          onClick={() => setActiveTemplate('ANALYTICS')}
          className={`flex flex-col items-center gap-0.5 py-1 px-2 rounded-xl transition-all cursor-pointer ${
            activeTemplate === 'ANALYTICS' ? 'text-orange-400 font-extrabold bg-slate-900 border border-orange-500/40 shadow-xs' : 'text-slate-400 hover:text-white'
          }`}
        >
          <Terminal className="w-4 h-4" />
          <span className="text-[10px]">Logs</span>
        </button>

        <button
          onClick={() => openVoice(true)}
          className={`flex flex-col items-center gap-0.5 py-1 px-2 rounded-xl transition-all cursor-pointer ${
            showVoice ? 'text-orange-400 font-extrabold bg-slate-900 border border-orange-500/40 shadow-xs' : 'text-slate-400 hover:text-white'
          }`}
          aria-label="Voice command"
        >
          <Mic className="w-4 h-4" />
          <span className="text-[10px]">Voice</span>
        </button>

        {/* Mobile Quick E-STOP Button */}
        <button
          onClick={systemState?.is_emergency_stop ? handleResetEmergencyStop : handleEmergencyStop}
          className={`flex flex-col items-center gap-0.5 py-1 px-2 rounded-xl transition-all cursor-pointer ${
            systemState?.is_emergency_stop
              ? 'bg-emerald-600 text-white animate-pulse shadow-sm'
              : 'bg-gradient-to-r from-red-600 to-red-700 text-white hover:from-red-500 hover:to-red-600 shadow-sm active:scale-95 border border-red-500/40'
          }`}
          title="Hardware Emergency Stop"
        >
          <AlertOctagon className="w-4 h-4" />
          <span className="text-[10px] font-extrabold">{systemState?.is_emergency_stop ? 'RESET' : 'E-STOP'}</span>
        </button>
      </nav>

      {/* Standard Operating Procedure (SOP) Modal */}
      <WarehouseSopModal
        isOpen={showSopModal}
        onClose={() => setShowSopModal(false)}
      />

      {/* Voice Command Panel (Ctrl + ,) */}
      <VoiceCommandModal
        isOpen={showVoice}
        onClose={closeVoice}
        connected={connected}
        listenRequest={voiceListenRequest}
      />
    </div>
  );
}
