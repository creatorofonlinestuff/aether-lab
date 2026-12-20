import { forwardRef, type ButtonHTMLAttributes } from 'react';
import { Slot } from '@radix-ui/react-slot';
import { cva, type VariantProps } from 'class-variance-authority';
import { cn } from '../../lib/utils';

const buttonVariants = cva('ui-btn', {
  variants: {
    variant: {
      primary: 'ui-btn--primary',
      outline: 'ui-btn--outline',
      ghost: 'ui-btn--ghost',
      cyan: 'ui-btn--cyan',
      amber: 'ui-btn--amber',
      danger: 'ui-btn--danger',
    },
    size: {
      sm: 'ui-btn--sm',
      md: 'ui-btn--md',
      icon: 'ui-btn--icon',
    },
  },
  defaultVariants: {
    variant: 'outline',
    size: 'sm',
  },
});

export interface ButtonProps
  extends ButtonHTMLAttributes<HTMLButtonElement>,
    VariantProps<typeof buttonVariants> {
  asChild?: boolean;
}

export const Button = forwardRef<HTMLButtonElement, ButtonProps>(
  ({ className, variant, size, asChild = false, ...props }, ref) => {
    const Comp = asChild ? Slot : 'button';
    return <Comp ref={ref} className={cn(buttonVariants({ variant, size }), className)} {...props} />;
  },
);
Button.displayName = 'Button';
