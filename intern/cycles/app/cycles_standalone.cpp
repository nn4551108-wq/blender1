/* SPDX-FileCopyrightText: 2011-2022 Blender Foundation
 *
 * SPDX-License-Identifier: Apache-2.0 */

#include <cstdio>

#include "device/device.h"
#include "scene/camera.h"
#include "scene/integrator.h"
#include "scene/scene.h"
#include "session/buffers.h"
#include "session/session.h"

#include "util/args.h"
#include "util/log.h"
#include "util/path.h"
#include "util/progress.h"
#include "util/string.h"
#ifdef WITH_CYCLES_STANDALONE_GUI
#  include "util/time.h"
#  include "util/transform.h"
#endif
#include "util/unique_ptr.h"
#include "util/version.h"

#ifdef WITH_USD
#  include "hydra/file_reader.h"
#endif

#include "app/cycles_xml.h"
#include "app/oiio_output_driver.h"

#ifdef WITH_CYCLES_STANDALONE_GUI
#  include "opengl/display_driver.h"
#  include "opengl/window.h"
#endif

CCL_NAMESPACE_BEGIN

struct RestirOptions {
  int use_restir = -1;
  int restir_di = -1;
  int restir_gi = -1;
  int use_initial_resampling = -1;
  int use_spatial_resampling = -1;
  int use_temporal = -1;
  int restir_pairwise = -1;
  int restir_unbiased = -1;
  int restir_volume_visibility = -1;
  int restir_volume_talbot = -1;

  int restir_di_spatial = -1;
  int restir_gi_spatial = -1;
  int restir_light_samples = -1;
  int restir_spatial_radius = -1;
  int restir_spatial_neighbors = -1;
  int restir_spatial_iterations = -1;
  int restir_temporal_frame_count = -1;

  float restir_temporal_normal_threshold = -1.0f;
  float restir_temporal_depth_threshold = -1.0f;

  int restir_di_temporal = -1;
  int restir_gi_temporal= -1;
  int restir_gi_temporal_max_samples = -1;
  int restir_gi_temporal_max_age = -1;
  int restir_gi_temporal_jacobian = -1;

  int restir_gi_spatial_max_samples = -1;
  float restir_gi_spatial_weight_clamp = -1.0f;
  float restir_gi_jacobian_clamp = -1.0f;
};

struct Options {
  unique_ptr<Session> session;
  Scene *scene;
  string filepath;
  int width, height;
  SceneParams scene_params;
  SessionParams session_params;
  RestirOptions restir;
  bool quiet;
  bool show_help, interactive, pause;
  string output_filepath;
  string output_pass;
} options;

static void session_print(const string &str)
{
  /* print with carriage return to overwrite previous */
  printf("\r%s", str.c_str());

  /* add spaces to overwrite longer previous print */
  static int maxlen = 0;
  const int len = str.size();
  maxlen = max(len, maxlen);

  for (int i = len; i < maxlen; i++) {
    printf(" ");
  }

  /* flush because we don't write an end of line */
  fflush(stdout);
}

static void session_print_status()
{
  string status;
  string substatus;

  /* get status */
  const double progress = options.session->progress.get_progress();
  options.session->progress.get_status(status, substatus);

  if (!substatus.empty()) {
    status += ": " + substatus;
  }

  /* print status */
  status = string_printf("Progress %05.2f   %s", progress * 100, status.c_str());
  session_print(status);
}

static BufferParams &session_buffer_params()
{
  static BufferParams buffer_params;
  buffer_params.width = options.width;
  buffer_params.height = options.height;
  buffer_params.full_width = options.width;
  buffer_params.full_height = options.height;

  return buffer_params;
}

static void scene_init()
{
  options.scene = options.session->scene.get();

  /* Read XML or USD */
#ifdef WITH_USD
  if (!string_endswith(string_to_lower(options.filepath), ".xml")) {
    HD_CYCLES_NS::HdCyclesFileReader::read(options.session.get(), options.filepath.c_str());
  }
  else
#endif
  {
    xml_read_file(options.scene, options.filepath.c_str());
  }

  /* Camera width/height override? */
  if (!(options.width == 0 || options.height == 0)) {
    options.scene->camera->set_full_width(options.width);
    options.scene->camera->set_full_height(options.height);
  }
  else {
    options.width = options.scene->camera->get_full_width();
    options.height = options.scene->camera->get_full_height();
  }

  /* Calculate Viewplane */
  options.scene->camera->compute_auto_viewplane();
}

// !!!(Tri): Verify; Apply CLI overrides after loading the scene.
static void scene_apply_options()
{
  Integrator *integrator = options.scene->integrator;
  const RestirOptions &restir = options.restir;

  if (restir.use_restir >= 0) {
    integrator->set_use_restir(restir.use_restir != 0);
  }
  if (restir.restir_di >= 0) {
    integrator->set_restir_di(restir.restir_di != 0);
  }
  if (restir.restir_gi >= 0) {
    integrator->set_restir_gi(restir.restir_gi != 0);
  }
  if (restir.use_initial_resampling >= 0) {
    integrator->set_use_initial_resampling(restir.use_initial_resampling != 0);
  }
  if (restir.use_spatial_resampling >= 0) {
    integrator->set_use_spatial_resampling(restir.use_spatial_resampling != 0);
  }
  if (restir.use_temporal >= 0) {
    integrator->set_use_temporal(restir.use_temporal != 0);
  }
  if (restir.restir_pairwise >= 0) {
    integrator->set_restir_pairwise(restir.restir_pairwise != 0);
  }
  if (restir.restir_unbiased >= 0) {
    integrator->set_restir_unbiased(restir.restir_unbiased != 0);
  }
  
  if (restir.restir_volume_visibility >= 0) {
    integrator->set_restir_volume_visibility(restir.restir_volume_visibility != 0);
  }

  if (restir.restir_volume_talbot >= 0) {
    integrator->set_restir_volume_talbot(restir.restir_volume_talbot != 0);
  }

  if (restir.restir_di_spatial >= 0) {
    integrator->set_restir_di_spatial(restir.restir_di_spatial != 0);
  }
  if (restir.restir_gi_spatial >= 0) {
    integrator->set_restir_gi_spatial(restir.restir_gi_spatial != 0);
  }
  if (restir.restir_light_samples >= 0) {
    integrator->set_restir_light_samples(restir.restir_light_samples);
  }
  if (restir.restir_spatial_radius >= 0) {
    integrator->set_restir_spatial_radius(restir.restir_spatial_radius);
  }
  if (restir.restir_spatial_neighbors >= 0) {
    integrator->set_restir_spatial_neighbors(restir.restir_spatial_neighbors);
  }
  if (restir.restir_spatial_iterations >= 0) {
    integrator->set_restir_spatial_iterations(restir.restir_spatial_iterations);
  }
  if (restir.restir_temporal_frame_count >= 0) {
    integrator->set_restir_temporal_frame_count(restir.restir_temporal_frame_count);
  }

  if (restir.restir_temporal_normal_threshold >= 0.0f) {
    integrator->set_restir_temporal_normal_threshold(
        restir.restir_temporal_normal_threshold);
  }
  if (restir.restir_temporal_depth_threshold >= 0.0f) {
    integrator->set_restir_temporal_depth_threshold(
        restir.restir_temporal_depth_threshold);
  }

  if (restir.restir_di_temporal >= 0) {
    integrator->set_restir_di_temporal(restir.restir_di_temporal != 0);
  }
  if (restir.restir_gi_temporal >= 0) {
    integrator->set_restir_gi_temporal(restir.restir_gi_temporal != 0);
  }
  if (restir.restir_gi_temporal_max_samples >= 1) {
    integrator->set_restir_gi_temporal_max_samples(
        restir.restir_gi_temporal_max_samples);
  }
  if (restir.restir_gi_temporal_max_age >= 1.0f) {
    integrator->set_restir_gi_temporal_max_age(
        restir.restir_gi_temporal_max_age);
  }
  if (restir.restir_gi_temporal_jacobian >= 0) {
    integrator->set_restir_gi_temporal_jacobian(
        restir.restir_gi_temporal_jacobian);
  }

  if (restir.restir_gi_spatial_max_samples >= 0) {
    integrator->set_restir_gi_spatial_max_samples(
        restir.restir_gi_spatial_max_samples);
  }
  if (restir.restir_gi_spatial_weight_clamp >= 0.0f) {
    integrator->set_restir_gi_spatial_weight_clamp(
        restir.restir_gi_spatial_weight_clamp);
  }
  if (restir.restir_gi_jacobian_clamp >= 0.0f) {
    integrator->set_restir_gi_jacobian_clamp(
        restir.restir_gi_jacobian_clamp);
  }
}

static void session_init()
{
  options.output_pass = "combined";
  options.session = make_unique<Session>(options.session_params, options.scene_params);

#ifdef WITH_CYCLES_STANDALONE_GUI
  if (!options.session_params.background) {
    options.session->set_display_driver(make_unique<OpenGLDisplayDriver>(
        window_opengl_context_enable, window_opengl_context_disable));
  }
#endif

  if (!options.output_filepath.empty()) {
    options.session->set_output_driver(make_unique<OIIOOutputDriver>(
        options.output_filepath, options.output_pass, session_print));
  }

  if (options.session_params.background && !options.quiet) {
    options.session->progress.set_update_callback([] { session_print_status(); });
  }
#ifdef WITH_CYCLES_STANDALONE_GUI
  else {
    options.session->progress.set_update_callback([] { window_redraw(); });
  }
#endif

  /* load scene */
  scene_init();
  scene_apply_options();

  /* add pass for output. */
  Pass *pass = options.scene->create_node<Pass>();
  pass->set_name(ustring(options.output_pass.c_str()));
  pass->set_type(PASS_COMBINED);

  options.session->reset(options.session_params, session_buffer_params());
  options.session->start();
}

static void session_exit()
{
  if (options.session) {
    options.session.reset();
  }

  if (options.session_params.background && !options.quiet) {
    session_print("Finished Rendering.");
    printf("\n");
  }
}

#ifdef WITH_CYCLES_STANDALONE_GUI
static void display_info(Progress &progress)
{
  static double latency = 0.0;
  static double last = 0;
  const double elapsed = time_dt();
  string str;
  string interactive;

  latency = (elapsed - last);
  last = elapsed;

  double total_time;
  double sample_time;
  string status;
  string substatus;

  progress.get_time(total_time, sample_time);
  progress.get_status(status, substatus);
  const double progress_val = progress.get_progress();

  if (!substatus.empty()) {
    status += ": " + substatus;
  }

  interactive = options.interactive ? "On" : "Off";

  str = string_printf(
      "%s"
      "        Time: %.2f"
      "        Latency: %.4f"
      "        Progress: %05.2f"
      "        Average: %.4f"
      "        Interactive: %s",
      status.c_str(),
      total_time,
      latency,
      progress_val * 100,
      sample_time,
      interactive.c_str());

  window_display_info(str.c_str());

  if (options.show_help) {
    window_display_help();
  }
}

static void display()
{
  options.session->draw();

  display_info(options.session->progress);
}

static void motion(const int x, const int y, int button)
{
  if (options.interactive) {
    Transform matrix = options.session->scene->camera->get_matrix();

    /* Translate */
    if (button == 0) {
      const float3 translate = make_float3(x * 0.01f, -(y * 0.01f), 0.0f);
      matrix = matrix * transform_translate(translate);
    }

    /* Rotate */
    else if (button == 2) {
      const float4 r1 = make_float4((float)x * 0.1f, 0.0f, 1.0f, 0.0f);
      matrix = matrix * transform_rotate(DEG2RADF(r1.x), make_float3(r1.y, r1.z, r1.w));

      const float4 r2 = make_float4(y * 0.1f, 1.0f, 0.0f, 0.0f);
      matrix = matrix * transform_rotate(DEG2RADF(r2.x), make_float3(r2.y, r2.z, r2.w));
    }

    /* Update and Reset */
    options.session->scene->camera->set_matrix(matrix);
    options.session->scene->camera->need_flags_update = true;
    options.session->scene->camera->need_device_update = true;

    options.session->reset(options.session_params, session_buffer_params());
  }
}

static void resize(const int width, const int height)
{
  options.width = width;
  options.height = height;

  if (options.session) {
    /* Update camera */
    options.session->scene->camera->set_full_width(options.width);
    options.session->scene->camera->set_full_height(options.height);
    options.session->scene->camera->compute_auto_viewplane();
    options.session->scene->camera->need_flags_update = true;
    options.session->scene->camera->need_device_update = true;

    options.session->reset(options.session_params, session_buffer_params());
  }
}

static void keyboard(unsigned char key)
{
  /* Toggle help */
  if (key == 'h') {
    options.show_help = !(options.show_help);

    /* Reset */
  }
  else if (key == 'r') {
    options.session->reset(options.session_params, session_buffer_params());

    /* Cancel */
  }
  else if (key == 27) {  // escape
    options.session->progress.set_cancel("Canceled");

    /* Pause */
  }
  else if (key == 'p') {
    options.pause = !options.pause;
    options.session->set_pause(options.pause);
  }

  /* Interactive Mode */
  else if (key == 'i') {
    options.interactive = !(options.interactive);

    /* Navigation */
  }
  else if (options.interactive && (key == 'w' || key == 'a' || key == 's' || key == 'd')) {
    Transform matrix = options.session->scene->camera->get_matrix();
    float3 translate;

    if (key == 'w') {
      translate = make_float3(0.0f, 0.0f, 0.1f);
    }
    else if (key == 's') {
      translate = make_float3(0.0f, 0.0f, -0.1f);
    }
    else if (key == 'a') {
      translate = make_float3(-0.1f, 0.0f, 0.0f);
    }
    else if (key == 'd') {
      translate = make_float3(0.1f, 0.0f, 0.0f);
    }

    matrix = matrix * transform_translate(translate);

    /* Update and Reset */
    options.session->scene->camera->set_matrix(matrix);
    options.session->scene->camera->need_flags_update = true;
    options.session->scene->camera->need_device_update = true;

    options.session->reset(options.session_params, session_buffer_params());
  }

  /* Set Max Bounces */
  else if (options.interactive && (key == '0' || key == '1' || key == '2' || key == '3')) {
    int bounce;
    switch (key) {
      case '0':
        bounce = 0;
        break;
      case '1':
        bounce = 1;
        break;
      case '2':
        bounce = 2;
        break;
      case '3':
        bounce = 3;
        break;
      default:
        bounce = 0;
        break;
    }

    options.session->scene->integrator->set_max_bounce(bounce);

    options.session->reset(options.session_params, session_buffer_params());
  }
}
#endif

static void parse_int(OIIO::cspan<const char *> argv, int *i)
{
  assert(argv.size() == 2);
  *i = atoi(argv[1]);
}

static void parse_float(OIIO::cspan<const char *> argv, float *f)
{
  assert(argv.size() == 2);
  *f = (float)atof(argv[1]);
}

static void parse_string(OIIO::cspan<const char *> argv, std::string *s)
{
  assert(argv.size() == 2);
  *s = argv[1];
}

static void options_parse(const int argc, const char **argv)
{
  options.width = 1024;
  options.height = 512;
  options.filepath = "";
  options.session = nullptr;
  options.quiet = false;
  options.session_params.use_auto_tile = false;
  options.session_params.tile_size = 0;

  /* device names */
  string device_names;
  string devicename = "CPU";
  bool list = false;

  /* List devices for which support is compiled in. */
  const vector<DeviceType> types = Device::available_types();
  for (const DeviceType type : types) {
    if (!device_names.empty()) {
      device_names += ", ";
    }

    device_names += Device::string_from_type(type);
  }

  /* shading system */
  string ssname = "svm";

  /* parse options */
  ArgParse ap;
  bool help = false;
  bool profile = false;
  bool version = false;
  string log_level;

  ap.usage("cycles [options] file.xml");
  ap.arg("filename").hidden().action([&](auto argv) { options.filepath = argv[0]; });
  ap.arg("--device %s:DEVICE").help("Devices to use: " + device_names).action([&](auto argv) {
    parse_string(argv, &devicename);
  });
#ifdef WITH_OSL
  ap.arg("--shadingsys %s:SHADINGSYSTEM")
      .help("Shading system to use: svm, osl")
      .action([&](auto argv) { parse_string(argv, &ssname); });
#endif
  ap.arg("--background", &options.session_params.background)
      .help("Render in background, without user interface");
  ap.arg("--quiet", &options.quiet).help("In background mode, don't print progress messages");
  ap.arg("--samples %d:SAMPLES").help("Number of samples to render").action([&](auto argv) {
    parse_int(argv, &options.session_params.samples);
  });
  /* ResTIR. */
  ap.arg("--restir %d:BOOL").help("Enable ReSTIR - Spatiotemporal reservoir resampling").action([&](auto argv) {
    parse_int(argv, &options.restir.use_restir);
  });
  ap.arg("--restir-di %d:BOOL").help("Enable ReSTIR DI").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_di);
  });
  ap.arg("--restir-gi %d:BOOL").help("Enable ReSTIR GI").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_gi);
  });
  ap.arg("--restir-initial %d:BOOL").help("Enable initial resampling").action([&](auto argv) {
    parse_int(argv, &options.restir.use_initial_resampling);
  });
  ap.arg("--restir-spatial %d:BOOL").help("Enable spatial resampling").action([&](auto argv) {
    parse_int(argv, &options.restir.use_spatial_resampling);
  });
  ap.arg("--restir-temporal %d:BOOL").help("Enable temporal resampling").action([&](auto argv) {
    parse_int(argv, &options.restir.use_temporal);
  });
  ap.arg("--restir-pairwise %d:BOOL").help("Enable pairwise ReSTIR").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_pairwise);
  });
  ap.arg("--restir-unbiased %d:BOOL").help("Enable unbiased ReSTIR").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_unbiased);
  });

  ap.arg("--restir-volume-visibility %d:BOOL").help("Enable volume occlusion and transmittance").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_volume_visibility);
  });

  ap.arg("--restir-volume-talbot %d:BOOL").help("Use Talbot MIS for volume spatial resampling").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_volume_talbot);
  });

  ap.arg("--restir-di-spatial %d:BOOL").help("Enable DI Spatial resampling").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_di_spatial);
  });
  ap.arg("--restir-gi-spatial %d:BOOL").help("Enable GI Spatial resampling").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_gi_spatial);
  });
  ap.arg("--restir-light-samples %d:COUNT").help("Number of initial light candidates").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_light_samples);
  });
  ap.arg("--restir-spatial-radius %d:PIXELS").help("Spatial resampling radius").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_spatial_radius);
  });
  ap.arg("--restir-spatial-neighbors %d:COUNT").help("Number of spatial neighbors").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_spatial_neighbors);
  });
  ap.arg("--restir-spatial-iterations %d:COUNT").help("Number of spatial resampling iterations").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_spatial_iterations);
  });
  ap.arg("--restir-temporal-frames %d:COUNT").help("Temporal reservoir history limit (frames)").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_temporal_frame_count);
  });

  ap.arg("--restir-temporal-normal-threshold %f:VALUE").help("Temporal normal cosine threshold").action([&](auto argv) {
    parse_float(argv, &options.restir.restir_temporal_normal_threshold);
  });
  ap.arg("--restir-temporal-depth-threshold %f:VALUE").help("Temporal relative depth threshold").action([&](auto argv) {
    parse_float(argv, &options.restir.restir_temporal_depth_threshold);
  });

  ap.arg("--restir-di-temporal %d:BOOL").help("Enable DI Temporal resampling").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_di_temporal);
  });
  ap.arg("--restir-gi-temporal %d:BOOL").help("Enable GI Temporal resampling").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_gi_temporal);
  });
  ap.arg("--restir-gi-temporal-max-samples %d:COUNT").help("Temporal Max Samples").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_gi_temporal_max_samples);
  });
  ap.arg("--restir-gi-temporal-max-age %d:COUNT").help("Temporal Max Age").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_gi_temporal_max_age);
  });
  ap.arg("--restir-gi-temporal-jacobian %d:BOOL").help("Temporal Jacobian").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_gi_temporal_jacobian);
  });

  ap.arg("--restir-gi-spatial-max-samples %d:COUNT").help("Spatial Max Samples").action([&](auto argv) {
    parse_int(argv, &options.restir.restir_gi_spatial_max_samples);
  });
  ap.arg("--restir-gi-spatial-weight-clamp %f:VALUE").help("Spatial Weight Clamp Threshold").action([&](auto argv) {
    parse_float(argv, &options.restir.restir_gi_spatial_weight_clamp);
  });
  ap.arg("--restir-gi-jacobian-clamp %f:VALUE").help("Jacobian Clamp Threshold").action([&](auto argv) {
    parse_float(argv, &options.restir.restir_gi_jacobian_clamp);
  });

  // TODO(Tri): Add options for adaptive-sampling, light-tree, caustics, & output color management...

  /* Output. */
  ap.arg("--output %s:OUTPUT").help("File path to write output image").action([&](auto argv) {
    parse_string(argv, &options.output_filepath);
  });
  ap.arg("--threads %d:THREADS").help("CPU Rendering Threads").action([&](auto argv) {
    parse_int(argv, &options.session_params.threads);
  });
  ap.arg("--width %d:WIDTH").help("Image width in pixelx").action([&](auto argv) {
    parse_int(argv, &options.width);
  });
  ap.arg("--height %d:HEIGHT").help("Image height in pixel").action([&](auto argv) {
    parse_int(argv, &options.height);
  });
  ap.arg("--tile-size %d:TILE_SIZE").help("Tile size in pixels").action([&](auto argv) {
    parse_int(argv, &options.session_params.tile_size);
  });
  ap.arg("--list-devices", &list).help("List information about all available devices");
  ap.arg("--profile", &profile).help("Enable profile logging");
  ap.arg("--log-level %s:LEVEL")
      .help("Log verbosity: fatal, error, warning, info, stats, debug")
      .action([&](auto argv) { parse_string(argv, &log_level); });
  ap.arg("--help", &help).help("Print help message");
  ap.arg("--version", &version).help("Print version number");

  if (ap.parse_args(argc, argv) < 0) {
    fprintf(stderr, "%s\n", ap.geterror().c_str());
    ap.print_help();
    exit(EXIT_FAILURE);
  }

  const RestirOptions &restir = options.restir;

  const int boolean_options[] = {
      restir.use_restir,
      restir.restir_di,
      restir.restir_gi,
      restir.use_initial_resampling,
      restir.restir_di_spatial,
      restir.restir_gi_spatial,
      restir.use_spatial_resampling,
      restir.restir_di_temporal,
      restir.restir_gi_temporal,
      restir.use_temporal,
      restir.restir_pairwise,
      restir.restir_unbiased,
      restir.restir_volume_visibility,
      restir.restir_volume_talbot,
  };

  for (const int value : boolean_options) {
    if (value < -1 || value > 1) {
      fprintf(stderr, "ReSTIR boolean options must be 0 or 1\n");
      exit(EXIT_FAILURE);
    }
  }

  if (restir.restir_light_samples < -1 ||
      restir.restir_spatial_radius < -1 ||
      restir.restir_spatial_neighbors < -1 ||
      restir.restir_spatial_iterations < -1 ||
      restir.restir_temporal_frame_count < -1 ||
      restir.restir_temporal_normal_threshold < -1.0f ||
      restir.restir_temporal_depth_threshold < -1.0f ||
      restir.restir_gi_temporal_max_samples < -1 ||
      restir.restir_gi_temporal_max_age < -1 ||
      restir.restir_gi_temporal_jacobian < -1 ||
      restir.restir_gi_spatial_max_samples < -1 ||
      restir.restir_gi_spatial_weight_clamp < -1.0f ||
      restir.restir_gi_jacobian_clamp < -1.0f) {
    fprintf(stderr, "ReSTIR numeric options must be non-negative\n");
    exit(EXIT_FAILURE);
  }

  if (!log_level.empty()) {
    log_level_set(log_level);
  }

  if (list) {
    const vector<DeviceInfo> devices = Device::available_devices();
    printf("Devices:\n");

    for (const DeviceInfo &info : devices) {
      printf("    %-10s%s%s\n",
             Device::string_from_type(info.type).c_str(),
             info.description.c_str(),
             (info.display_device) ? " (display)" : "");
    }

    exit(EXIT_SUCCESS);
  }
  else if (version) {
    printf("%s\n", CYCLES_VERSION_STRING);
    exit(EXIT_SUCCESS);
  }
  else if (help || options.filepath.empty()) {
    ap.print_help();
    exit(EXIT_SUCCESS);
  }

  options.session_params.use_profiling = profile;

  if (ssname == "osl") {
    options.scene_params.shadingsystem = SHADINGSYSTEM_OSL;
  }
  else if (ssname == "svm") {
    options.scene_params.shadingsystem = SHADINGSYSTEM_SVM;
  }

#ifndef WITH_CYCLES_STANDALONE_GUI
  options.session_params.background = true;
#endif

  if (options.session_params.tile_size > 0) {
    options.session_params.use_auto_tile = true;
  }

  /* find matching device */
  const DeviceType device_type = Device::type_from_string(devicename.c_str());
  vector<DeviceInfo> devices = Device::available_devices(DEVICE_MASK(device_type));

  bool device_available = false;
  if (!devices.empty()) {
    options.session_params.device = devices.front();
    device_available = true;
  }

  /* handle invalid configurations */
  if (options.session_params.device.type == DEVICE_NONE || !device_available) {
    fprintf(stderr, "Unknown device: %s\n", devicename.c_str());
    exit(EXIT_FAILURE);
  }
#ifdef WITH_OSL
  else if (!(ssname == "osl" || ssname == "svm")) {
    fprintf(stderr, "Unknown shading system: %s\n", ssname.c_str());
    exit(EXIT_FAILURE);
  }
  else if (options.scene_params.shadingsystem == SHADINGSYSTEM_OSL &&
           options.session_params.device.type != DEVICE_CPU)
  {
    fprintf(stderr, "OSL shading system only works with CPU device\n");
    exit(EXIT_FAILURE);
  }
#endif
  else if (options.session_params.samples < 0) {
    fprintf(stderr, "Invalid number of samples: %d\n", options.session_params.samples);
    exit(EXIT_FAILURE);
  }
  else if (options.filepath.empty()) {
    fprintf(stderr, "No file path specified\n");
    exit(EXIT_FAILURE);
  }
}

CCL_NAMESPACE_END

using namespace ccl;

int main(const int argc, const char **argv)
{
  log_init(nullptr);
  path_init();
  options_parse(argc, argv);

#ifdef WITH_CYCLES_STANDALONE_GUI
  if (options.session_params.background) {
#endif
    session_init();
    options.session->wait();
    session_exit();
#ifdef WITH_CYCLES_STANDALONE_GUI
  }
  else {
    const string title = "Cycles: " + path_filename(options.filepath);

    /* init/exit are callback so they run while GL is initialized */
    window_main_loop(title.c_str(),
                     options.width,
                     options.height,
                     session_init,
                     session_exit,
                     resize,
                     display,
                     keyboard,
                     motion);
  }
#endif

  return 0;
}
