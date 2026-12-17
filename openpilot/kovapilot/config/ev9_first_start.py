"""One-time opt-out for the EV9 distribution, before any managed process starts."""
MARKER = "KovaEv9LongOffInitializedV1"
LONG = "AlphaLongitudinalEnabled"


def initialize_longitudinal_off(params):
  # A fresh install or a migration from another fork must not inherit an opt-in.
  # Later starts respect the native switch and all original capability checks.
  if params.get_bool(MARKER):
    return
  params.put_bool(LONG, False, block=True)
  if params.get(LONG) is not False:
    raise RuntimeError("Could not confirm initial longitudinal opt-out")
  params.put_bool(MARKER, True, block=True)
  if not params.get_bool(MARKER):
    raise RuntimeError("Could not persist EV9 initialization")
