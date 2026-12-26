"""Recompile only the GLIM translation units touched by the experiment."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path
import os
import shlex
import subprocess

WS = Path('/root/ros2_ws')
SOURCE = WS / 'src/glim/src/glim'
BUILD = WS / 'build/glim'
CMAKE = BUILD / 'CMakeFiles/glim.dir'
HERE = Path('/work/src')
TEMP = Path('/tmp')


def edit(src, before, after):
    if src.count(before) != 1:
        raise RuntimeError(f'GLIM integration point changed: {before}')
    return src.replace(before, after)


def instrument(path, digest):
    raw = (SOURCE / path).read_bytes()
    if sha256(raw).hexdigest() != digest:
        raise RuntimeError(f'Expected GLIM 2262aafa2369 source for {path}')
    src = raw.decode()
    if 'global_mapping_pose_graph.cpp' in path:
        import loop_drain
        src = loop_drain.instrument(src, edit, os.environ['IIRE_LOOP_POLICY'], os.environ.get('IIRE_LOOP_GATE'))
    elif 'preprocess/' in path:
        src = edit(src, ': params(params) {', ': params(params) {\n  mt.seed(iire::seed());')
        call = '    frame = gtsam_points::randomgrid_sampling(frame, params.downsample_resolution, rate, mt, params.num_threads);'
        if os.environ.get('IIRE_CONTROLLED') == '1':
            serial = call.replace('params.num_threads', '1')
            src = edit(src, call, serial)
            call = serial
        src = edit(src, call, '    const auto original = frame;\n' + call + """
    if (iire::enabled('C')) {
      static const auto T = Config(GlobalConfig::get_config_path("config_sensors"))
        .param<Eigen::Isometry3d>("sensors", "T_lidar_imu", Eigen::Isometry3d::Identity());
      frame = iire::balance(original, frame, raw_points->stamp, T.linear().col(2),
                            params.distance_near_thresh, params.distance_far_thresh, params.num_threads);
    }""")
        src = edit(src, '  PreprocessCallbacks::on_filtering_finished(frame);',
                   """  if (iire::enabled('C')) iire::log_filtered(raw_points->stamp, frame->size());
  PreprocessCallbacks::on_filtering_finished(frame);""")
    else:
        src = edit(src, '  last_T_target_imu.setIdentity();',
                   '  mt.seed(iire::seed());\n  last_T_target_imu.setIdentity();')
        src = edit(src, '  if (current == 0) {', """  const auto& f = frames[current];
  if (iire::enabled('C')) {
    iire::publish_up(f->stamp, f->T_world_lidar.linear().row(2).transpose());
  }
  const Eigen::Isometry3d predicted = f->T_world_imu;
  if (current == 0) {""")
        old = 'gtsam::noiseModel::Isotropic::Precision(6, 1e3)'
        if src.count(old) != 2:
            raise RuntimeError('Unexpected scan matching factor count')
        src = src.replace(old, 'match_model')
        src = edit(src, '  // TODO: Extract a relative pose covariance from a frame-to-model matching result?',
                   """  auto match_model = iire::match_noise(matching_cost_factors, values, current, f->stamp,
                                       f->T_world_imu.linear().row(2).transpose());
  if (iire::enabled('B')) {
    static const Config pre(GlobalConfig::get_config_path("config_preprocess"));
    static const double near = pre.param<double>("preprocess", "distance_near_thresh", 0.2);
    static const double far = pre.param<double>("preprocess", "distance_far_thresh", 10.0);
    if (!f->raw_frame->raw_points) throw std::runtime_error("B requires keep_raw_points");
    iire::add_floor(factors, X(current), current, f->stamp, f->raw_frame->raw_points->points,
                    f->T_lidar_imu.inverse(), predicted, near, far);
  }""")
    target = TEMP / Path(path).name
    target.write_text('#include "fusion.hpp"\n' + src)
    return target


def main():
    originals = {
        'preprocess/cloud_preprocessor.cpp': '7cd07271d1e500abbbc868168678f7addcffc057485b3c0f9fa0c7be8ccbb5b2',
        'odometry/odometry_estimation_cpu.cpp': '861bcc97eae827ca2356ac0844da6d5b3577a963ec04c6eb92ebb03d5ed9917e',
    }
    if os.environ.get('IIRE_LOOP_POLICY') in ('drain', 'verified', 'refined'):
        originals['mapping/global_mapping_pose_graph.cpp'] = (
            'a30ca7841412d982bb8b9c251a287493950e89a279afec959c83d0767550e99b')
    sources = [instrument(k, v) for k, v in originals.items()]
    sources += [HERE / name for name in ('adaptive.cpp', 'floor.cpp', 'sampling.cpp', 'test.cpp')]
    flags = []
    for line in (CMAKE / 'flags.make').read_text().splitlines():
        if line.startswith('CXX_'):
            flags.extend(shlex.split(line.split('=', 1)[1]))
    flags += ['-I/work/src', '-Werror=return-type']
    link = shlex.split((CMAKE / 'link.txt').read_text())
    link[link.index('-o') + 1] = '/tmp/libglim.so'
    for path in originals:
        link[link.index('CMakeFiles/glim.dir/src/glim/' + path + '.o')] = '/tmp/' + Path(path).name + '.o'
    link[link.index('-o'):link.index('-o')] = ['/tmp/' + p.name + '.o' for p in sources[len(originals):-1]]
    def compile_unit(src):
        print('Compiling', src.name, flush=True)
        subprocess.run(['/usr/bin/c++', *flags, '-c', str(src), '-o', '/tmp/' + src.name + '.o'], check=True)

    with ThreadPoolExecutor(max_workers=3) as pool:
        list(pool.map(compile_unit, sources))
    subprocess.run(link + ['-Wl,--no-undefined'], cwd=BUILD, check=True)
    subprocess.run(['c++', '/tmp/test.cpp.o', '-L/tmp', '-lglim', '-L/usr/local/lib', '-lgtsam_points',
                    '-lgtsam', '-fopenmp', '-o', '/tmp/check'], check=True)
    subprocess.run(['/tmp/check'], env=dict(os.environ, LD_LIBRARY_PATH='/tmp:/usr/local/lib'), check=True)
    import shutil
    shutil.copyfile('/tmp/libglim.so', '/tmp/out/libglim.so')


if __name__ == '__main__':
    main()
