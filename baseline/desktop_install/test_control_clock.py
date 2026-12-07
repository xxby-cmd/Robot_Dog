"""Control-clock compatibility and rollback contracts, independent of a live VM."""
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'go2_jazzy'))
from control_clock import select,library_path


class ControlClockTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.home=Path(self.temp.name)/'home'
        self.ros=Path(self.temp.name)/'ros'
        self.package=self.home/'ros2_ws/install/robotdog_native_clock'
        self.share=self.package/'share/robotdog_native_clock'
        self.share.mkdir(parents=True)
        self.version='4.48.1-1noble.test'
        self.headers={'controller_manager.hpp':b'public manager API',
                      'controller_spec.hpp':b'public controller API','sleeping_policies.hpp':b'public policy API'}
        for name,data in self.headers.items():
            path=self.ros/'include/controller_manager/controller_manager'/name
            path.parent.mkdir(parents=True,exist_ok=True);path.write_bytes(data)
        (self.package/'lib').mkdir()
        (self.package/'lib/libcontroller_manager.so').write_bytes(b'fixture, never loaded')
        (self.share/'clock-support.json').write_text(json.dumps({'schema':1,'supported':True,
            'controller_manager_debian_version':self.version,'source_commit':'pinned-fixture'}))
        (self.share/'provenance.json').write_text(json.dumps({'public_headers':{
            name:hashlib.sha256(data).hexdigest() for name,data in self.headers.items()}}))

    def tearDown(self):self.temp.cleanup()

    def selected(self,mode='auto',version=None):
        return select(self.home,self.ros,mode,lambda:self.version if version is None else version)

    def test_verified_build_uses_native_library_directory(self):
        choice=self.selected()
        self.assertEqual(choice['mode'],'native')
        self.assertEqual(Path(choice['directory']),self.package/'lib')

    def test_package_upgrade_cannot_silently_load_old_override(self):
        choice=self.selected(version='4.49.0-1noble.test')
        self.assertEqual(choice['mode'],'system')
        with self.assertRaises(RuntimeError):self.selected('native',version='4.49.0-1noble.test')

    def test_changed_or_incomplete_public_headers_reject_override(self):
        (self.ros/'include/controller_manager/controller_manager/controller_spec.hpp').write_bytes(b'changed ABI')
        self.assertEqual(self.selected()['mode'],'system')
        with self.assertRaises(RuntimeError):self.selected('native')
        (self.share/'provenance.json').write_text('{"public_headers":{}}')
        self.assertEqual(self.selected()['mode'],'system')

    def test_unsupported_build_ignores_leftover_library(self):
        (self.share/'clock-support.json').write_text('{"schema":1,"supported":false}')
        self.assertEqual(self.selected()['mode'],'system')
        self.assertTrue((self.package/'lib/libcontroller_manager.so').exists())
        (self.share/'clock-support.json').write_text('[]')
        self.assertEqual(self.selected()['mode'],'system')

    def test_explicit_rollback_does_not_depend_on_valid_build_metadata(self):
        (self.share/'clock-support.json').write_text('broken metadata')
        choice=self.selected('system')
        self.assertEqual(choice['mode'],'system')
        previous=os.pathsep.join([str(self.package/'lib'),'/other/library',str(self.package/'lib')])
        paths=library_path(choice,previous,self.home).split(os.pathsep)
        self.assertEqual(paths[0],str(self.ros/'lib'))
        self.assertNotIn(str(self.package/'lib'),paths)
        self.assertIn('/other/library',paths)

    def test_missing_library_preserves_system_mode_but_forced_native_fails(self):
        (self.package/'lib/libcontroller_manager.so').unlink()
        self.assertEqual(self.selected()['mode'],'system')
        with self.assertRaises(RuntimeError):self.selected('native')


if __name__=='__main__':unittest.main()
