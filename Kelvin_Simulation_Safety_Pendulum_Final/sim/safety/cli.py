"""Shared active-braking options for the live runner, recorder and experiments."""

from .core import SafetyConfig


def add_braking_arguments(parser):
    defaults = SafetyConfig()
    parser.add_argument('--safety-filter',choices=('supervisor','cbf_scalar','cbf_vector'),default='supervisor',
                        help='Experimental horizontal command filter; CBF is not hardware-validated')
    parser.add_argument('--safety-motion-coverage',choices=('on','off'),default='off')
    parser.add_argument('--safety-preserve-plan',choices=('on','off'),default='off',
                        help='Bounded route pause for low-speed coverage-only overrides')
    parser.add_argument('--safety-recovery-policy',choices=('legacy','reason-aware'),default='legacy')
    parser.add_argument('--safety-brake-mode', choices=('zero_target', 'model_decel'),
                        default='zero_target')
    parser.add_argument('--active-brake-tau', type=float, default=defaults.active_brake_tau,
                        help='Candidate velocity-response model [s]; not the monitor response delay')
    parser.add_argument('--active-brake-decel', type=float, default=defaults.active_brake_decel,
                        help='Model-requested deceleration [m/s^2], NOT a guaranteed physical bound')
    parser.add_argument('--active-brake-max-command', type=float, default=defaults.active_brake_max_command,
                        help='Counter-velocity command norm limit [m/s]')
    parser.add_argument('--active-brake-tail-gain', type=float, default=defaults.active_brake_tail_gain,
                        help='Counter-command taper near the stop threshold [dimensionless]')


def braking_options(args):
    return dict(filter_method=getattr(args,'safety_filter','supervisor'),
                reason_aware_recovery=getattr(args,'safety_recovery_policy','legacy')=='reason-aware',
                require_motion_coverage=getattr(args,'safety_motion_coverage','off')=='on',
                preserve_coverage_plan=getattr(args,'safety_preserve_plan','off')=='on',
                brake_mode=args.safety_brake_mode,
                active_brake_tau=args.active_brake_tau,
                active_brake_decel=args.active_brake_decel,
                active_brake_max_command=args.active_brake_max_command,
                active_brake_tail_gain=args.active_brake_tail_gain)


def validate_braking_arguments(parser, args):
    try:
        SafetyConfig(**braking_options(args))
    except ValueError as error:
        parser.error(str(error))
    if getattr(args, 'safety', 'on') == 'off' and args.safety_brake_mode != 'zero_target':
        parser.error('--safety-brake-mode model_decel requires --safety on')
    if getattr(args,'safety','on')=='off' and getattr(args,'safety_filter','supervisor')!='supervisor':
        parser.error('--safety-filter cbf requires --safety on')
