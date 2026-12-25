"""computation.py: How a stage calls its expensive pure computations.

A stage that receives a ``compute`` object calls ``compute(function, *arguments)``
instead of ``function(*arguments)``. The object may keep the results, so that a later
process does not repeat them.

Copyright: Aaron John Sabu
"""


class DirectComputation:
    """Call the function and keep nothing."""

    def __call__(self, function, *arguments, **options):
        """Return ``function(*arguments, **options)``; its exceptions propagate."""
        return function(*arguments, **options)


compute_directly = DirectComputation()
