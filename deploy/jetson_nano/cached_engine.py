"""Read-only saved replay using the actual pair JPEGs recorded by the viewer.

Inference uses the unchanged shared engine. Cached replay publishes the same
saved frame/telemetry atomically, without decoding and encoding it again.
"""
import base64
import copy
from pathlib import Path
from .viewer_engine import ComparisonEngine as SharedEngine
from .angular_motion import unavailable_angular_motion


class ComparisonEngine(SharedEngine):
    def _render_frame(self,index):
        if self._session['mode']!='recorded':
            return super()._render_frame(index)
        folder=self.root/'results'/self._session['run_id']
        jpeg=folder/'comparison_frames'/('%06d.jpg'%index)
        # Cache is tied to this display width; otherwise use shared rendering.
        if self.display_width!=960 or not jpeg.is_file():
            return super()._render_frame(index)
        row=copy.deepcopy(self._run['_rows'][index])
        if row.get('selected') is None or row.get('state')!='tracking':
            row['angular_motion']=unavailable_angular_motion(row['timestamp_ms'],'no_selected_observation')
        else:
            row.setdefault('angular_motion',unavailable_angular_motion(row['timestamp_ms'],'saved_log_has_no_angular_motion'))
        times=self._run['_times'].get(index,{})
        row['timings']={'backend_ms':times.get('backend_ms'),
                        'processing_ms':times.get('processing_ms',row.get('processing_latency_ms')),
                        'source':'saved benchmark'}
        row['sensor_to_output_latency_ms']=None
        row['target_found']=row.get('selected') is not None
        self._row=row; self._raw=None
        encoded=base64.b64encode(jpeg.read_bytes()).decode('ascii')
        with self._condition:
            self._packet={'revision':self._packet['revision']+1,'image_base64':encoded,
                          'frame':copy.deepcopy(row),'session':dict(self._session),'error':self._error}
            self._condition.notify_all()

    def _load(self,command):
        super()._load(command)
        if self._session['mode']=='recorded':
            path=self.root/'results'/self._session['run_id']/'run.json'
            import json
            info=json.loads(path.read_text()).get('calibration')
            if info is not None:
                self._session['calibration']=info
                self._publish()
