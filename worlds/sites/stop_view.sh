#!/usr/bin/env bash
# Close any Gazebo site viewer started by view_site.sh (leaves the stack's Gazebo alone).
pkill -f "worlds/sites/[^ ]*/sar_site_" 2>/dev/null
sleep 2
echo "site viewers left: $(pgrep -fc 'worlds/sites/[^ ]*/sar_site_')"
