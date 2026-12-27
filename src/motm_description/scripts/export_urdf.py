#!/usr/bin/env python3
"""Export the xacro-expanded robot (motm.urdf.xacro, default arguments) as a plain URDF for MATLAB (importrobot).
package://<pkg>/... mesh URIs are replaced by absolute file paths (the installed share directory of <pkg>) so MATLAB can resolve them.
usage: export_urdf.py [out.urdf]      default: ~/omron_ws/matlab/motm.urdf        (use matlab/export_urdf.sh: it sources ROS first)"""
import os
import re
import sys

import xacro
from ament_index_python.packages import get_package_share_directory as share

out = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/omron_ws/matlab/motm.urdf')
xml = xacro.process_file(os.path.join(share('motm_description'), 'urdf', 'motm.urdf.xacro'),
                         mappings={'controllers_file': '/unused/controllers.yaml'}).toxml()
xml = re.sub(r'package://([^/"]+)/', lambda m: share(m.group(1)) + '/', xml)
with open(out, 'w') as f:
    f.write(xml)
print(f'wrote {out} ({len(xml)} bytes, {xml.count("<link ")} links, {xml.count("<joint ")} joints)')
