import { forwardRef, type ComponentPropsWithoutRef, type ElementRef } from 'react';
import * as SliderPrimitive from '@radix-ui/react-slider';
import { cn } from '../../lib/utils';

export const Slider = forwardRef<
  ElementRef<typeof SliderPrimitive.Root>,
  ComponentPropsWithoutRef<typeof SliderPrimitive.Root>
>(({ className, ...props }, ref) => (
  <SliderPrimitive.Root ref={ref} className={cn('ui-slider', className)} {...props}>
    <SliderPrimitive.Track className="ui-slider-track">
      <SliderPrimitive.Range className="ui-slider-range" />
    </SliderPrimitive.Track>
    <SliderPrimitive.Thumb className="ui-slider-thumb" />
  </SliderPrimitive.Root>
));
Slider.displayName = 'Slider';
