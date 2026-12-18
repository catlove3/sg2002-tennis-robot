"""Optional speed sensitivity experiment on a disposable replay copy."""

from pathlib import Path

from prepare import replace_one


def apply():
    # Map the route core's levels to the paired 22% dead zone, 50% scale,
    # and min(90, 84) request. All wire levels 11..43 are reachable.
    world = Path("shadow/sim/world.hpp")
    hook = "const int mode=dynamics.transfer;"
    world.write_text(replace_one(world.read_text(), hook, """
        if (std::getenv("TEN_CARD_RPM")) {
            const int level=std::max(11, (v*43+32)/65);
            return requested<0 ? -level : level;
        }
        """ + hook))

    # Switch only the controller priors in the capped runs. The true
    # gears, inertia, perturbations, serial transactions and judge stay fixed.
    replay = Path("shadow/replay.cpp")
    hook = "Host host(in,true_chart,p,r.seed);"
    replay.write_text(replace_one(replay.read_text(), hook, """
    if (const char* rpm=std::getenv("TEN_CARD_RPM")) {
        const int scale=std::stoi(rpm);
        assert(scale==120 || scale==150);
        DYN.wmax=in.vmax=std::acos(-1.)*.062*(scale*.43)/60.;
        in.track=.175;
        in.dead=.100; in.rise=.100; in.latch=.015; in.brake_delay=0.;
        DYN.fitted_brake=in.brake=.084;
        DYN.terminal_brake=.084;
        DYN.lead_l=DYN.lead_h=0.;
        for (int j=0;j<17;j++){
            const double d=std::max(0.,in.knots[j]-.100);
            in.spin[j]=in.forward[j]=d+.07*std::expm1(-d/.100);
        }
    }
    """ + hook))
    # Only the installed adapter omits the speed observation. Preserve
    # its uncalibrated wait without changing the fixed 10 ms simulator clock.
    bridge = Path("shadow/sim/filtered.rs")
    bridge.write_text(replace_one(
        bridge.read_text(), "tennis_route::coast::observe(row);",
        'if std::env::var_os("TEN_FIXED_BRAKE").is_none() { tennis_route::coast::observe(row); }',
    ))


if __name__ == "__main__":
    apply()
