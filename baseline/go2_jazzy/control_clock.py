"""Select a version-checked control library without changing system packages."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys


def select(home=None, ros=None, mode=None, version_reader=None):
    home=Path.home() if home is None else Path(home)
    ros=Path('/opt/ros/jazzy') if ros is None else Path(ros)
    mode=os.environ.get('ROBOTDOG_CONTROL_CLOCK','auto') if mode is None else mode
    if mode not in ('auto','native','system'):
        raise ValueError('ROBOTDOG_CONTROL_CLOCK must be auto, native, or system')
    package=home/'ros2_ws/install/robotdog_native_clock'
    system=ros/'lib'
    if mode=='system':return {'mode':'system','directory':str(system),'reason':'explicit_rollback'}
    try:
        share=package/'share/robotdog_native_clock'
        state=json.loads((share/'clock-support.json').read_text())
        provenance=json.loads((share/'provenance.json').read_text())
        if not isinstance(state,dict) or not isinstance(provenance,dict):
            raise RuntimeError('控制时间构建记录格式不完整')
        if state.get('schema')!=1 or state.get('supported') is not True:
            raise RuntimeError('构建时控制组件版本或头文件未通过核对')
        if version_reader is None:
            version=subprocess.check_output(['dpkg-query','-W','-f=${Version}','ros-jazzy-controller-manager'],
                                            text=True,timeout=5).strip()
        else:version=version_reader()
        if version!=state['controller_manager_debian_version']:
            raise RuntimeError('控制组件软件包版本已变化，请重新应用工程更新')
        names={'controller_manager.hpp','controller_spec.hpp','sleeping_policies.hpp'}
        if not isinstance(provenance['public_headers'],dict) or set(provenance['public_headers'])!=names:
            raise RuntimeError('控制组件公开头文件核验清单不完整')
        for name,expected in provenance['public_headers'].items():
            header=ros/'include/controller_manager/controller_manager'/name
            if hashlib.sha256(header.read_bytes()).hexdigest()!=expected:
                raise RuntimeError('控制组件头文件已变化，请重新应用工程更新')
        library=package/'lib/libcontroller_manager.so'
        if not library.is_file():raise RuntimeError('已核对的控制时间运行库尚未构建')
        return {'mode':'native','directory':str(library.parent),'reason':'version_and_headers_matched',
                'controller_manager_version':version,'source_commit':state['source_commit']}
    except (OSError,ValueError,KeyError,RuntimeError,subprocess.SubprocessError) as error:
        if mode=='native':raise RuntimeError('原生控制时间修正未就绪：'+str(error)) from error
        return {'mode':'system','directory':str(system),'reason':str(error),'notice':'控制时间修正未启用，本次保留原控制器。'}


def library_path(selection, previous, home=None):
    home=Path.home() if home is None else Path(home)
    managed=home/'ros2_ws/install/robotdog_native_clock/lib'
    result=[selection['directory']]
    for value in previous.split(os.pathsep):
        if value and Path(value).resolve()!=managed.resolve() and value not in result:result.append(value)
    return os.pathsep.join(result)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['env','status'])
    args=parser.parse_args()
    try:selected=select()
    except (RuntimeError,ValueError) as error:parser.exit(1,str(error)+'\n')
    if args.action=='status':print(json.dumps(selected,ensure_ascii=False))
    else:
        if selected.get('notice'):print(selected['notice']+' '+selected['reason'],file=sys.stderr)
        print(library_path(selected,os.environ.get('LD_LIBRARY_PATH','')))


if __name__=='__main__':main()
