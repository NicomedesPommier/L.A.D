// AVEDU/avedu/src/components/bench/TrajectoryOverlay.jsx

import React, { useMemo } from "react";

/**
 * TrajectoryOverlay
 *
 * SVG-based trajectory viewer for Controller A/B Bench.
 * It overlays controller trajectories on top of a shared reference path.
 *
 * Expected report format:
 * - report.referencePath: [{ x, y }, ...]
 * - report.trials: [
 *     {
 *       controllerId,
 *       controllerName,
 *       controllerType,
 *       trialIndex,
 *       trajectory: [{ t, x, y, yaw, steering, collision, collisionCount }, ...]
 *     }
 *   ]
 *
 * It also supports:
 * - report.controllers[*].trialMetrics[*].trajectory
 */

const DEFAULT_PALETTE = [
  "#38bdf8",
  "#f97316",
  "#22c55e",
  "#a855f7",
  "#ef4444",
  "#eab308",
  "#14b8a6",
  "#f43f5e",
];

function isFinitePoint(point) {
  return (
    point &&
    Number.isFinite(Number(point.x)) &&
    Number.isFinite(Number(point.y))
  );
}

function formatNumber(value, digits = 2) {
  const number = Number(value);

  if (!Number.isFinite(number)) {
    return "—";
  }

  return number.toFixed(digits);
}

function getControllerLabel(controller) {
  if (!controller) return "Unknown controller";

  return (
    controller.controllerName ||
    controller.name ||
    controller.controllerId ||
    "Unknown controller"
  );
}

function getControllerType(controller) {
  return controller?.controllerType || controller?.type || "Custom";
}

function flattenTrialsFromReport(report) {
  if (!report) {
    return [];
  }

  if (Array.isArray(report.trials) && report.trials.length > 0) {
    return report.trials;
  }

  if (Array.isArray(report.controllers)) {
    return report.controllers.flatMap((controller) => {
      const trialMetrics = controller.trialMetrics || [];

      return trialMetrics.map((trial, index) => ({
        ...trial,
        controllerId: trial.controllerId || controller.controllerId,
        controllerName: trial.controllerName || controller.controllerName,
        controllerType: trial.controllerType || controller.controllerType,
        trialIndex: trial.trialIndex ?? index,
      }));
    });
  }

  return [];
}

function groupTrialsByController(trials) {
  const grouped = new Map();

  trials.forEach((trial) => {
    const key =
      trial.controllerId ||
      trial.controllerName ||
      `controller_${grouped.size + 1}`;

    if (!grouped.has(key)) {
      grouped.set(key, {
        controllerId: trial.controllerId || key,
        controllerName: trial.controllerName || key,
        controllerType: trial.controllerType || "Custom",
        trials: [],
      });
    }

    grouped.get(key).trials.push(trial);
  });

  return Array.from(grouped.values());
}

function collectAllPoints(referencePath, controllerGroups) {
  const points = [];

  if (Array.isArray(referencePath)) {
    referencePath.forEach((point) => {
      if (isFinitePoint(point)) {
        points.push(point);
      }
    });
  }

  controllerGroups.forEach((group) => {
    group.trials.forEach((trial) => {
      const trajectory = trial.trajectory || [];

      trajectory.forEach((point) => {
        if (isFinitePoint(point)) {
          points.push(point);
        }
      });
    });
  });

  return points;
}

function computeBounds(points) {
  if (!points.length) {
    return {
      minX: -1,
      maxX: 1,
      minY: -1,
      maxY: 1,
    };
  }

  const xs = points.map((point) => Number(point.x));
  const ys = points.map((point) => Number(point.y));

  const minX = Math.min(...xs);
  const maxX = Math.max(...xs);
  const minY = Math.min(...ys);
  const maxY = Math.max(...ys);

  const rangeX = Math.max(maxX - minX, 1e-6);
  const rangeY = Math.max(maxY - minY, 1e-6);

  const paddingX = rangeX * 0.08;
  const paddingY = rangeY * 0.08;

  return {
    minX: minX - paddingX,
    maxX: maxX + paddingX,
    minY: minY - paddingY,
    maxY: maxY + paddingY,
  };
}

function createProjector(bounds, width, height, margin) {
  const innerWidth = Math.max(width - margin * 2, 1);
  const innerHeight = Math.max(height - margin * 2, 1);

  const rangeX = Math.max(bounds.maxX - bounds.minX, 1e-6);
  const rangeY = Math.max(bounds.maxY - bounds.minY, 1e-6);

  const scale = Math.min(innerWidth / rangeX, innerHeight / rangeY);

  const usedWidth = rangeX * scale;
  const usedHeight = rangeY * scale;

  const offsetX = margin + (innerWidth - usedWidth) / 2;
  const offsetY = margin + (innerHeight - usedHeight) / 2;

  return function project(point) {
    const x = offsetX + (Number(point.x) - bounds.minX) * scale;
    const y = offsetY + (bounds.maxY - Number(point.y)) * scale;

    return {
      x,
      y,
    };
  };
}

function polylinePoints(points, project) {
  return (points || [])
    .filter(isFinitePoint)
    .map((point) => {
      const projected = project(point);
      return `${formatNumber(projected.x, 1)},${formatNumber(projected.y, 1)}`;
    })
    .join(" ");
}

function getCollisionPoints(trial) {
  const trajectory = trial.trajectory || [];

  return trajectory.filter((point) => {
    return point.collision === true || point.collided === true;
  });
}

function getRepresentativeTrial(group) {
  if (!group?.trials?.length) {
    return null;
  }

  const successfulTrial = group.trials.find((trial) => trial.success === true);

  return successfulTrial || group.trials[0];
}

export default function TrajectoryOverlay({
  report,
  trials,
  referencePath,
  selectedControllerId,
  onSelectController,
  width = 720,
  height = 420,
  margin = 32,
  showLegend = true,
  showAllTrials = true,
  showCollisions = true,
  title = "Overlaid Controller Trajectories",
}) {
  const allTrials = useMemo(() => {
    return trials || flattenTrialsFromReport(report);
  }, [trials, report]);

  const controllerGroups = useMemo(() => {
    return groupTrialsByController(allTrials);
  }, [allTrials]);

  const path = useMemo(() => {
    return referencePath || report?.referencePath || [];
  }, [referencePath, report]);

  const allPoints = useMemo(() => {
    return collectAllPoints(path, controllerGroups);
  }, [path, controllerGroups]);

  const bounds = useMemo(() => {
    return computeBounds(allPoints);
  }, [allPoints]);

  const project = useMemo(() => {
    return createProjector(bounds, width, height, margin);
  }, [bounds, width, height, margin]);

  const referencePolyline = useMemo(() => {
    return polylinePoints(path, project);
  }, [path, project]);

  if (!controllerGroups.length && (!path || path.length === 0)) {
    return (
      <div className="trajectory-overlay trajectory-overlay--empty">
        <div className="trajectory-overlay__header">
          <h3>{title}</h3>
          <p>No trajectory data available yet.</p>
        </div>
      </div>
    );
  }

  return (
    <div className="trajectory-overlay">
      <div className="trajectory-overlay__header">
        <div>
          <h3>{title}</h3>
          <p>
            Trajectories are shown under the same reference path, map, and start
            pose.
          </p>
        </div>

        <div className="trajectory-overlay__meta">
          <span>
            Controllers: <strong>{controllerGroups.length}</strong>
          </span>
          <span>
            Trials: <strong>{allTrials.length}</strong>
          </span>
        </div>
      </div>

      <div className="trajectory-overlay__canvas-wrap">
        <svg
          className="trajectory-overlay__svg"
          viewBox={`0 0 ${width} ${height}`}
          role="img"
          aria-label="Overlaid controller trajectories"
        >
          <rect
            x="0"
            y="0"
            width={width}
            height={height}
            rx="14"
            className="trajectory-overlay__background"
          />

          <g className="trajectory-overlay__grid">
            {[0.25, 0.5, 0.75].map((ratio) => (
              <React.Fragment key={ratio}>
                <line
                  x1={width * ratio}
                  y1={margin}
                  x2={width * ratio}
                  y2={height - margin}
                />
                <line
                  x1={margin}
                  y1={height * ratio}
                  x2={width - margin}
                  y2={height * ratio}
                />
              </React.Fragment>
            ))}
          </g>

          {referencePolyline && (
            <polyline
              points={referencePolyline}
              fill="none"
              stroke="currentColor"
              strokeWidth="4"
              strokeLinecap="round"
              strokeLinejoin="round"
              className="trajectory-overlay__reference"
            />
          )}

          {controllerGroups.map((group, groupIndex) => {
            const color = DEFAULT_PALETTE[groupIndex % DEFAULT_PALETTE.length];
            const isSelected =
              selectedControllerId &&
              selectedControllerId === group.controllerId;

            const representativeTrial = getRepresentativeTrial(group);
            const visibleTrials = showAllTrials
              ? group.trials
              : representativeTrial
                ? [representativeTrial]
                : [];

            return (
              <g
                key={group.controllerId || groupIndex}
                className={
                  isSelected
                    ? "trajectory-overlay__controller trajectory-overlay__controller--selected"
                    : "trajectory-overlay__controller"
                }
                onClick={() => {
                  if (onSelectController) {
                    onSelectController(group);
                  }
                }}
                style={{ "--trajectory-color": color }}
              >
                {visibleTrials.map((trial, trialIndex) => {
                  const points = polylinePoints(trial.trajectory || [], project);
                  const isRepresentative = trial === representativeTrial;

                  if (!points) {
                    return null;
                  }

                  return (
                    <polyline
                      key={trial.trialId || `${group.controllerId}_${trialIndex}`}
                      points={points}
                      fill="none"
                      stroke={color}
                      strokeWidth={isRepresentative || !showAllTrials ? 3 : 1.6}
                      strokeOpacity={
                        isSelected || !selectedControllerId
                          ? isRepresentative
                            ? 0.95
                            : 0.42
                          : 0.18
                      }
                      strokeLinecap="round"
                      strokeLinejoin="round"
                      className="trajectory-overlay__trajectory"
                    />
                  );
                })}

                {showCollisions &&
                  group.trials.flatMap((trial, trialIndex) => {
                    const collisionPoints = getCollisionPoints(trial);

                    return collisionPoints.map((point, collisionIndex) => {
                      const projected = project(point);

                      return (
                        <g
                          key={`${group.controllerId}_${trialIndex}_collision_${collisionIndex}`}
                          className="trajectory-overlay__collision"
                        >
                          <circle
                            cx={projected.x}
                            cy={projected.y}
                            r="5"
                            fill={color}
                            stroke="white"
                            strokeWidth="1.5"
                          />
                          <line
                            x1={projected.x - 4}
                            y1={projected.y - 4}
                            x2={projected.x + 4}
                            y2={projected.y + 4}
                            stroke="white"
                            strokeWidth="1.5"
                          />
                          <line
                            x1={projected.x + 4}
                            y1={projected.y - 4}
                            x2={projected.x - 4}
                            y2={projected.y + 4}
                            stroke="white"
                            strokeWidth="1.5"
                          />
                        </g>
                      );
                    });
                  })}
              </g>
            );
          })}

          {path.length > 0 && isFinitePoint(path[0]) && (
            <g className="trajectory-overlay__start">
              <circle
                cx={project(path[0]).x}
                cy={project(path[0]).y}
                r="6"
              />
              <text
                x={project(path[0]).x + 9}
                y={project(path[0]).y - 9}
              >
                start
              </text>
            </g>
          )}

          {path.length > 1 && isFinitePoint(path[path.length - 1]) && (
            <g className="trajectory-overlay__finish">
              <circle
                cx={project(path[path.length - 1]).x}
                cy={project(path[path.length - 1]).y}
                r="6"
              />
              <text
                x={project(path[path.length - 1]).x + 9}
                y={project(path[path.length - 1]).y + 16}
              >
                finish
              </text>
            </g>
          )}
        </svg>
      </div>

      {showLegend && (
        <div className="trajectory-overlay__legend">
          <div className="trajectory-overlay__legend-item trajectory-overlay__legend-item--reference">
            <span />
            <strong>Reference path</strong>
          </div>

          {controllerGroups.map((group, index) => {
            const color = DEFAULT_PALETTE[index % DEFAULT_PALETTE.length];
            const representativeTrial = getRepresentativeTrial(group);
            const trialCount = group.trials.length;

            return (
              <button
                key={group.controllerId || index}
                type="button"
                className={
                  selectedControllerId === group.controllerId
                    ? "trajectory-overlay__legend-item trajectory-overlay__legend-item--selected"
                    : "trajectory-overlay__legend-item"
                }
                onClick={() => {
                  if (onSelectController) {
                    onSelectController(group);
                  }
                }}
              >
                <span style={{ background: color }} />
                <strong>{getControllerLabel(group)}</strong>
                <small>
                  {getControllerType(group)} · {trialCount} trial
                  {trialCount === 1 ? "" : "s"}
                  {representativeTrial?.success === false ? " · failed" : ""}
                </small>
              </button>
            );
          })}
        </div>
      )}

      <div className="trajectory-overlay__footer">
        <p>
          Collisions are marked directly on the trajectory. Repeated trials are
          drawn with lower opacity; the representative successful trial is
          emphasized.
        </p>
      </div>
    </div>
  );
}
