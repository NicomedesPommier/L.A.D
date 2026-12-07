// ResizeHandle — thin draggable separator between tiled panels.
// Wraps react-resizable-panels' <Separator> with a centered grip.

import React from 'react';
import { Separator } from 'react-resizable-panels';
// Styles live in the map-runner sheet; imported here so pages that use this
// handle without MapRunner (e.g. SimulatorPage) still get them.
import '../../../styles/components/_map-runner.scss';

export default function ResizeHandle({ orientation = 'horizontal' }) {
  return (
    <Separator className={`resize-handle resize-handle--${orientation}`}>
      <div className="resize-handle__grip" />
    </Separator>
  );
}
