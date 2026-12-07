// RunnerSimScene — the R3F scene graph for the Map Runner: floor/road meshes,
// physics world, the QCar, its sensors (LIDAR, cameras), and path visualizers.
//
// Pure Three.js / react-three-fiber — no DOM styling lives here.

import React, { Suspense, useMemo } from 'react';
import { OrbitControls, useTexture } from '@react-three/drei';
import { Physics, RigidBody, CuboidCollider } from '@react-three/rapier';

import { ASSET_REGISTRY } from '../assets/AssetLibrary';
import RoadMesh from '../RoadMesh';
import { RoadFeatures } from '../RoadFeatures';
import { findIntersections } from '../roadGeometry';
import RoadView from '../road/RoadView';
import OdomPathPublisher from '../OdomPathPublisher';
import PlannedPathViz from '../PlannedPathViz';
import LaneletMapViz from '../LaneletMapViz';
import GoalPicker from '../GoalPicker';
import StartPicker from '../StartPicker';
import DebugLayer from '../DebugLayer';
import LidarSensor from '../LidarSensor';
import QCarCameras from '../QCarCameras';
import { QCarBody, CG_WORLD, GROUND_Y } from '../../simulator/QCarBody';
import { useCmdVelSubscriber } from '../../../hooks/useCmdVelSubscriber';
import { useQCarSensorSim } from '../../../hooks/useQCarSensorSim';
import OdomEstimate from '../OdomEstimate';
import { isLadMap } from '../lanelet/laneletModel';
import { generateLanelets } from '../lanelet/laneletGen';
import { resolveFloor } from '../lanelet/floors';
import LaneletRoadsView from '../lanelet/LaneletRoadsView';
import { TrafficLights, StopSigns, Pedestrians, Obstacles, NpcCars, AreaStructures } from '../lanelet/MapActors';

const SKY_COLOR    = '#9ccfff';  // hue ≈ 105 (OpenCV) — outside every detector's HSV range
const GROUND_COLOR = '#4a4a4a';  // dark grey — a shade lighter than asphalt (#2b2b2b) so roads stay visible

// ── Floor image texture ──────────────────────────────────────────────────────────

function FloorImageMesh({ imageUrl, width = 20, height = 20 }) {
  const texture = useTexture(imageUrl);
  return (
    <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.001, 0]} receiveShadow>
      <planeGeometry args={[width, height]} />
      <meshStandardMaterial map={texture} />
    </mesh>
  );
}

// ── Map colliders ────────────────────────────────────────────────────────────────

function GeneratedMapColliders({ assets }) {
  return (
    <>
      {assets.map((item, i) => {
        const AssetInfo = ASSET_REGISTRY[item.type];
        if (!AssetInfo) return null;
        const Cmp = AssetInfo.component;
        const pos = item.position || [0, 0, 0];
        const rot = item.rotation || [0, 0, 0];
        const sc  = item.scale    || [1, 1, 1];
        return AssetInfo.type === 'obstacle'
          ? <RigidBody key={i} type="fixed" position={pos} rotation={rot} collisionGroups={CG_WORLD}><Cmp scale={sc} /></RigidBody>
          : <Cmp key={i} position={pos} rotation={rot} scale={sc} />;
      })}
    </>
  );
}

function Ground() {
  return (
    <RigidBody type="fixed" restitution={0.1} friction={0.8}>
      <CuboidCollider args={[50, 0.05, 50]} position={[0, -0.05, 0]} collisionGroups={CG_WORLD} />
      {/* Opaque dark-grey ground. Kept low-saturation and below the lane
          detector's "white" brightness (V ≥ 180) under full sun, and NOT
          green — sunlit grass falls in the traffic-light detector's green-lamp
          HSV range and would read as a permanent green light. */}
      <mesh receiveShadow rotation={[-Math.PI / 2, 0, 0]}>
        <planeGeometry args={[100, 100]} />
        <meshStandardMaterial color={GROUND_COLOR} roughness={0.95} />
      </mesh>
    </RigidBody>
  );
}

export default function RunnerSimScene({
  mapData, carRef, onScan, onFrames, resetKey, namespace, goalMode = false, twinCmdRef = null, twin = false,
  followEstimate = false, sensorErrorsRef = null, driftRef = null,
  startMode = false, startOverride = null, onStartPick = null,
}) {
  // Digital twin: the physical QCar's motor commands drive the car instead of
  // the workspace's <ns>/cmd_vel (see useQCarTwinCmd).
  const wsCmdRef = useCmdVelSubscriber(namespace);
  const cmdRef = twinCmdRef ?? wsCmdRef;
  // Raw encoder + gyro like the real car (for the QCar Odometry block); the real
  // car publishes its own in the twin.
  useQCarSensorSim(carRef, namespace, !twin, sensorErrorsRef);

  // Lanelet2 maps from the Map Creator (*.ladmap.json): roads, lights, walkers,
  // obstacles and NPC cars are all generated from the project (map frame).
  const lad = isLadMap(mapData) ? mapData : null;
  const ladGen = useMemo(() => {
    if (!lad) return null;
    try { return generateLanelets(lad); } catch (e) { console.error('[LadMap] generation failed', e); return null; }
  }, [lad]);
  const ladFloor = lad ? resolveFloor(lad.floor) : null;

  const imgW      = ladFloor?.width  ?? mapData?.imageSize?.width  ?? 20;
  const imgH      = ladFloor?.height ?? mapData?.imageSize?.height ?? 20;
  let arenaHalf   = Math.max(imgW, imgH) / 2 + 2;
  if (lad?.junctions?.length) {
    arenaHalf = Math.max(arenaHalf, ...lad.junctions.map((j) => Math.max(Math.abs(j.x), Math.abs(j.y)) + 2));
  }
  // Map heading θ == QCarBody yaw (forward = (cos yaw, 0, -sin yaw)).
  // A start picked with 🚗 Set Start (startOverride, sim coords) wins over the map's.
  const spawnPos  = startOverride
    ? [startOverride.x, GROUND_Y, startOverride.z]
    : lad?.spawn
      ? [lad.spawn.x, GROUND_Y, -lad.spawn.y]
      : mapData?.spawnPoint
        ? [mapData.spawnPoint.x, GROUND_Y, mapData.spawnPoint.z]
        : [0, GROUND_Y, 0];
  const spawnYaw  = startOverride ? startOverride.yaw
    : lad?.spawn ? lad.spawn.yaw : (mapData?.spawnPoint?.yaw ?? 0);
  return (
    <>
      {/* ── Sunny day ─────────────────────────────────────────────────────
          Sky + matching fog give a clear horizon in both the main view and the
          car's camera feeds (off-screen cameras render scene.background too).
          Light budget: on flat ground, sky (1.1) + sun (2.6 × sin 51°) ≈ π,
          i.e. a surface renders at roughly its own albedo colour — white lane
          paint stays bright, asphalt stays dark, so the perception nodes'
          HSV thresholds keep working. */}
      <color attach="background" args={[SKY_COLOR]} />
      <fog attach="fog" args={[SKY_COLOR, 30, 120]} />
      <hemisphereLight args={['#eaf4ff', '#7a7466', 1.1]} />
      <directionalLight
        position={[30, 45, 20]}
        intensity={2.6}
        color="#fff4e2"
        castShadow
        shadow-mapSize-width={2048}
        shadow-mapSize-height={2048}
        shadow-camera-left={-20}
        shadow-camera-right={20}
        shadow-camera-top={20}
        shadow-camera-bottom={-20}
        shadow-camera-near={1}
        shadow-camera-far={150}
        shadow-bias={-0.0005}
      />
      {mapData?.imageData && (
        <Suspense fallback={null}>
          <FloorImageMesh imageUrl={mapData.imageData} width={imgW} height={imgH} />
        </Suspense>
      )}
      {ladFloor && (
        <Suspense fallback={null}>
          <FloorImageMesh imageUrl={ladFloor.url} width={ladFloor.width} height={ladFloor.height} />
        </Suspense>
      )}
      {ladGen && (
        <>
          <LaneletRoadsView render={ladGen.render} />
          <TrafficLights lights={ladGen.render.lights} project={lad} namespace={namespace} />
          <StopSigns signs={ladGen.render.signs} />
        </>
      )}
      {/* New PathPhalt-style road model (Road Designer) */}
      {mapData?.roadModel && (
        <Suspense fallback={null}>
          <RoadView model={mapData.roadModel} />
        </Suspense>
      )}
      {/* Legacy roads from the old Map Creator (backward compatible) */}
      {(mapData?.roads || []).map((road) => (
        <RoadMesh key={road.id} road={road} />
      ))}
      <RoadFeatures
        intersections={findIntersections(mapData?.roads || [])}
        features={mapData?.roadFeatures || []}
      />
      <Physics key={resetKey} gravity={[0, -9.81, 0]}>
        <Ground />
        {mapData && <GeneratedMapColliders assets={mapData.assets || []} />}
        {ladGen && (
          <>
            <Obstacles obstacles={lad.obstacles} />
            <AreaStructures areas={ladGen.render.areas} />
            <Pedestrians pedestrians={lad.pedestrians} carRef={carRef} />
            <NpcCars npcCars={lad.npcCars} graph={ladGen.graph} render={ladGen.render} project={lad} carRef={carRef} />
          </>
        )}
        <QCarBody rigidBodyRef={carRef} cmdRef={cmdRef} namespace={namespace}
          position={spawnPos} yaw={spawnYaw} arenaHalf={arenaHalf} publishTf={!twin} publishOdom={!followEstimate} />
        {/* Twin mode: the real car's lidar and cameras own /scan and /camera/*. */}
        {!twin && <LidarSensor carRef={carRef} onScan={onScan} namespace={namespace} />}
        <OdomPathPublisher carRef={carRef} namespace={namespace} waypoints={mapData?.waypoints || []} publishOdom={!followEstimate} />
      </Physics>
      {(mapData?.waypoints || []).map((w, i) => (
        <mesh key={i} position={[w.x, GROUND_Y + 0.05, w.z]}>
          <sphereGeometry args={[0.06, 12, 12]} />
          <meshStandardMaterial color="#22d3ee" emissive="#0891b2" emissiveIntensity={0.6} />
        </mesh>
      ))}
      {/* Debug overlays (main view only — the car cameras don't see them):
          live path the follower is tracking (orange), the open Lanelet2 map. */}
      <DebugLayer>
        <PlannedPathViz namespace={namespace} />
      </DebugLayer>
      <LaneletMapViz namespace={namespace} />
      <OdomEstimate carRef={carRef} namespace={namespace} followEstimate={followEstimate} driftRef={driftRef} />
      <GoalPicker namespace={namespace} active={goalMode} />
      <StartPicker namespace={namespace} active={startMode} defaultYaw={spawnYaw} onPick={onStartPick} />
      {!twin && <QCarCameras carRef={carRef} onFrames={onFrames} namespace={namespace} />}
      {/* Set Start uses press-and-drag, so the camera mustn't orbit meanwhile. */}
      <OrbitControls makeDefault enabled={!startMode} enableDamping minDistance={0.3} maxDistance={50} target={[0, 0.1, 0]} />
    </>
  );
}
