#!/usr/bin/env python3
"""Compatibility entry: explicit outputs are honoured; default remains preview."""
import sys
from twist_output import SensorFreshnessGate, VelocityGate, main

if __name__ == '__main__':
    arguments=sys.argv[1:]
    if not any(value=='--output-topic' or value.startswith('--output-topic=') for value in arguments):
        arguments += ['--output-topic','/neupan_comm_preview/cmd_vel']
    main(arguments)
