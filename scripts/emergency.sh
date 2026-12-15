#!/bin/bash
# Simulated critical fault (e.g. battery critical / motor fault) -> EMERGENCY landing
echo emergency > /dev/udp/127.0.0.1/15001
echo "EMERGENCY signal sent to the supervisor."
