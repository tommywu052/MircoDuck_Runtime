"""Use the unchanged evaluator with a distinct, recorded transition diagnostic."""
import navigation_response_probe
from navigation_transition_probe import TransitionProbe
navigation_response_probe.ResponseProbe=TransitionProbe
from evaluate_isaac_navigation import main

if __name__=='__main__':main()
