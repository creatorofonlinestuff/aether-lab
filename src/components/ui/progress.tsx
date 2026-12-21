import type { HTMLAttributes } from 'react';
import { cn } from '../../lib/utils';

export interface ProgressProps extends HTMLAttributes<HTMLDivElement> {
  value?: number;
  max?: number;
  tone?: 'cyan' | 'amber' | 'danger' | 'ok';
}

export function Progress({ className, value = 0, max = 100, tone = 'cyan', ...props }: ProgressProps) {
  const clamped = Math.max(0, Math.min(max, value));
  const percent = max > 0 ? (clamped / max) * 100 : 0;
  return (
    <div
      className={cn('ui-progress', className)}
      role="progressbar"
      aria-valuemin={0}
      aria-valuemax={max}
      aria-valuenow={clamped}
      {...props}
    >
      <span className={`ui-progress-indicator ui-progress-indicator--${tone}`} style={{ width: `${percent}%` }} />
    </div>
  );
}
