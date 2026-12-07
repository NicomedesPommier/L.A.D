// panels.jsx — thin wrapper over react-resizable-panels v4.
//
// In v4 a bare-number size prop means PIXELS (v2/v3 treated numbers as
// percentages). Sizing panels in pixels is almost never what this app wants,
// so this wrapper coerces numeric sizes to "%" strings — both `minSize={20}`
// and `minSize="20%"` mean 20 percent. Import Panel/Group from here instead
// of from react-resizable-panels (same pattern as ResizeHandle wrapping
// Separator).

import React from 'react';
import { Group, Panel as BasePanel, Separator } from 'react-resizable-panels';

const pct = (v) => (typeof v === 'number' ? `${v}%` : v);

export function Panel({ defaultSize, minSize, maxSize, collapsedSize, ...rest }) {
  return (
    <BasePanel
      defaultSize={pct(defaultSize)}
      minSize={pct(minSize)}
      maxSize={pct(maxSize)}
      collapsedSize={pct(collapsedSize)}
      {...rest}
    />
  );
}

export { Group, Separator };
