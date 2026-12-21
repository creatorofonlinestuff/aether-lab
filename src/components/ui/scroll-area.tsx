import type { HTMLAttributes } from 'react';
import { cn } from '../../lib/utils';

/**
 * Lightweight scroll region. The repo does not depend on
 * @radix-ui/react-scroll-area, so this preserves the shadcn API surface with
 * native overflow scrolling and styled scrollbars.
 */
export function ScrollArea({ className, ...props }: HTMLAttributes<HTMLDivElement>) {
  return <div className={cn('ui-scroll-area', className)} {...props} />;
}
