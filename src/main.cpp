#include <iostream>
#include <string>
#include <vector>

#include "pipeline.h"
#include "viewer.h"

using namespace aether;

inline auto print_help( ) -> void
{
	std::cout << "Aether: 3D Nebula Reconstruction and Visualization from 2D Images (C++)\n\n";
	std::cout << "Usage: aether <command> [options]\n\n";
	std::cout << "Commands:\n";
	std::cout << "  visualize        Reconstruct and render a nebula in 3D\n";
	std::cout << "  generate-sample  Generate a synthetic nebula test image\n";
	std::cout << "  export           Process and export 3D geometry to file\n";
	std::cout << "  download         Download an archive from URL or Kaggle\n";
	std::cout << "  selftest         Run built-in tests\n";
}

inline auto has_flag( const std::vector< std::string >& args, const std::string& name ) -> bool
{
	for ( auto& a : args ) {
		if ( a == name )
			return true;
	}
	return false;
}

inline auto get_value( const std::vector< std::string >& args, const std::string& name, const std::string& def = "" ) -> std::string
{
	for ( size_t i = 0; i + 1 < args.size( ); ++i ) {
		if ( args[ i ] == name )
			return args[ i + 1 ];
	}
	return def;
}

inline auto save_frame( const std::string& path, const frame& fr ) -> void
{
	ensure_parent( path );
	save_png( path, fr.width, fr.height, fr.rgb.data( ), 3 );
}

inline auto run_selftest( ) -> int
{
	int passed = 0, failed = 0;
	auto check = [ & ]( const std::string& name, bool ok ) {
		if ( ok ) {
			passed++;
			std::cout << "[PASS] " << name << '\n';
		}
		else {
			failed++;
			std::cout << "[FAIL] " << name << '\n';
		}
	};

	// Synthetic nebula
	auto img = generate_synthetic_nebula( 64, 64, 42 );
	check( "synthetic nebula shape", img.width == 64 && img.height == 64 && img.channels == 3 );
	bool in_range = true;
	for ( float v : img.data ) {
		if ( v < 0.0f || v > 1.0f )
			in_range = false;
	}
	check( "synthetic nebula range", in_range );

	// Astronomical depth
	astronomical_depth_estimator astro( 0.5, 1.2 );
	auto depth = astro.estimate( img );
	float dmin = depth.data[ 0 ], dmax = depth.data[ 0 ];
	for ( float v : depth.data ) {
		dmin = std::min( dmin, v );
		dmax = std::max( dmax, v );
	}
	check( "astronomical depth normalized", depth.width == 64 && dmin >= 0.0f && dmax <= 1.0f + 1e-5f );

	// Point cloud
	point_cloud cloud;
	point_cloud_reconstructor pc_rec;
	pc_rec.threshold = 0.05;
	pc_rec.reconstruct( img, depth, cloud );
	check( "point cloud reconstruction", cloud.size( ) > 0 && cloud.colors.size( ) == cloud.size( ) * 3 );

	// Mesh
	mesh m;
	mesh_reconstructor mesh_rec;
	mesh_rec.resolution_scale = 0.5;
	mesh_rec.threshold = 0.0;
	mesh_rec.reconstruct( img, depth, m );
	check( "mesh reconstruction", m.n_points( ) > 0 && m.n_triangles( ) > 0 && m.rgb.size( ) == m.n_points( ) * 3 );
	check( "mesh normals", m.normals.size( ) == m.n_points( ) );

	// Volume
	volume vol;
	volume_reconstructor vol_rec;
	vol_rec.depth_layers = 16;
	vol_rec.reconstruct( img, depth, vol );
	check( "volume reconstruction", vol.nx > 0 && vol.nz == 16 && vol.density.size( ) == ( size_t )vol.nx * vol.ny * vol.nz );

	// Spectral
	spectral_decomposer dec;
	auto ch = dec.decompose( img, "hubble_sho" );
	auto sho = dec.to_sho_rgb( ch );
	check( "spectral decompose sho", ch.ha.width == 64 && sho.channels == 3 );
	ionization_model ion;
	auto idepths = ion.compute_ionization_depths( depth, ch );
	check( "ionization depths", idepths.count( "oiii" ) && idepths.count( "ha" ) && idepths.count( "sii" ) );
	spectral_reconstructor srec;
	std::map< std::string, mesh > shells = srec.reconstruct_concentric_shells( ch, idepths, 0.5 );
	check( "spectral shells", shells.count( "oiii" ) && shells[ "oiii" ].n_points( ) > 0 );

	// Morphology
	auto model = create_morphology_model( "bipolar", 45.0, 30.0 );
	auto rot = model.get_rotation_matrix( );
	bool ortho = true;
	for ( int i = 0; i < 3; ++i ) {
		for ( int j = 0; j < 3; ++j ) {
			float s = 0.0f;
			for ( int k = 0; k < 3; ++k )
				s += rot[ i ][ k ] * rot[ j ][ k ];
			auto expected = ( i == j ) ? 1.0f : 0.0f;
			if ( std::fabs( s - expected ) > 1e-4f )
				ortho = false;
		}
	}
	check( "rotation matrix orthogonality", ortho );
	check( "bipolar density positive", model.compute_density( 0.0f, 0.0f, 0.0f ) >= 0.0f );
	check( "toroidal density positive", create_morphology_model( "toroidal" ).compute_density( 0.65f, 0.0f, 0.0f ) >= 0.0f );
	check( "ellipsoidal density positive", create_morphology_model( "ellipsoidal" ).compute_density( 0.0f, 0.0f, 0.0f ) >= 0.0f );

	morphological_deprojector deproj;
	deproj.model = model;
	point_cloud dcloud;
	deproj.deproject_point_cloud( img, dcloud, 500 );
	check( "deproject point cloud", dcloud.size( ) > 0 && dcloud.colors.size( ) == dcloud.size( ) * 3 );
	auto dmesh = deproj.deproject_surface_mesh( img, 24, 0.15f );
	check( "deproject surface mesh", dmesh.n_points( ) > 0 && dmesh.rgb.size( ) == dmesh.n_points( ) * 3 );
	auto dvol = deproj.deproject_volume( img, 16 );
	check( "deproject volume", dvol.nx == 16 && dvol.has_rgb( ) );

	// Pipeline end to end
	aether_config cfg;
	cfg.depth.model_type = "astronomical";
	cfg.geometry.representation = "point_cloud";
	nebula_pipeline pipe( cfg );
	auto res_pc = pipe.process( img );
	check( "pipeline point cloud", res_pc.cloud.size( ) > 0 );
	cfg.geometry.representation = "mesh";
	cfg.geometry.mesh.resolution_scale = 0.5;
	nebula_pipeline pipe_mesh( cfg );
	auto res_mesh = pipe_mesh.process( img );
	check( "pipeline mesh", res_mesh.geometry_mesh.n_triangles( ) > 0 );
	cfg.geometry.representation = "volume";
	cfg.geometry.volume.depth_layers = 12;
	nebula_pipeline pipe_vol( cfg );
	auto res_vol = pipe_vol.process( img );
	check( "pipeline volume", res_vol.vol.nz == 12 );
	cfg.geometry.representation = "mesh";
	cfg.spectral.enabled = true;
	cfg.geometry.mesh.resolution_scale = 0.5;
	nebula_pipeline pipe_spec( cfg );
	auto res_spec = pipe_spec.process( img, "mesh", true, false );
	check( "pipeline spectral", res_spec.spectral && res_spec.shells.count( "ha" ) );

	// Rendering
	scene_view view = pipe.build_scene( res_pc );
	auto fr = pipe.render( res_pc );
	check( "software render", fr.width == 1024 && fr.height == 768 && fr.rgb.size( ) == ( size_t )fr.width * fr.height * 3 );

	// Exports
	auto tmp = std::filesystem::temp_directory_path( );
	export_point_cloud( ( tmp / "aether_test_cloud.ply" ).string( ), res_pc.cloud );
	check( "export point cloud ply", std::filesystem::exists( tmp / "aether_test_cloud.ply" ) );
	export_volume( ( tmp / "aether_test_volume.vtk" ).string( ), res_vol.vol );
	check( "export volume vtk", std::filesystem::exists( tmp / "aether_test_volume.vtk" ) );

	// MiDaS ONNX
	auto model_path = find_midas_model_path( );
	if ( !model_path.empty( ) ) {
		try {
			midas_depth_estimator midas( model_path );
			auto md = midas.estimate( img );
			bool ok = md.width == 64 && md.height == 64;
			check( "midas onnx inference", ok );
		}
		catch ( const std::exception& e ) {
			std::cerr << "midas error: " << e.what( ) << '\n';
			check( "midas onnx inference", false );
		}
	}
	else
		std::cout << "[SKIP] midas onnx inference (model not found)\n";

	std::cout << "\n" << passed << " passed, " << failed << " failed\n";
	return failed == 0 ? 0 : 1;
}

auto main( int argc, char** argv ) -> int
{
	std::vector< std::string > all_args( argv + 1, argv + argc );
	if ( all_args.empty( ) || all_args[ 0 ] == "--help" || all_args[ 0 ] == "-h" ) {
		print_help( );
		return 0;
	}
	auto command = all_args[ 0 ];
	std::vector< std::string > args( all_args.begin( ) + 1, all_args.end( ) );

	try {
		if ( command == "selftest" )
			return run_selftest( );

		if ( command == "generate-sample" ) {
			auto output = get_value( args, "--output", "data/samples/sample_nebula.png" );
			auto width = std::stoi( get_value( args, "--width", "512" ) );
			auto height = std::stoi( get_value( args, "--height", "512" ) );
			auto seed = ( unsigned )std::stoul( get_value( args, "--seed", "42" ) );
			auto img = generate_synthetic_nebula( width, height, seed );
			save_image( output, img );
			std::cout << "Sample nebula written to " << output << '\n';
			return 0;
		}

		if ( command == "download" ) {
			download_and_extract( get_value( args, "--url" ), get_value( args, "--kagglehub" ),
								  get_value( args, "--dest", "data/dataset" ) );
			return 0;
		}

		if ( command != "visualize" && command != "export" ) {
			std::cerr << "Unknown command: " << command << '\n';
			return 1;
		}

		auto cfg = load_config( get_value( args, "--config", "config/default.yaml" ) );
		auto device = get_value( args, "--device" );
		if ( !device.empty( ) )
			cfg.device = device;
		auto model = get_value( args, "--model" );
		if ( !model.empty( ) )
			cfg.depth.model_type = model;
		auto rep = get_value( args, "--rep" );
		if ( !rep.empty( ) )
			cfg.geometry.representation = rep;
		auto scale = get_value( args, "--scale" );
		if ( !scale.empty( ) ) {
			cfg.geometry.point_cloud.depth_scale = std::stod( scale );
			cfg.geometry.mesh.depth_scale = std::stod( scale );
		}
		auto threshold = get_value( args, "--threshold" );
		if ( !threshold.empty( ) ) {
			cfg.geometry.mesh.threshold = std::stod( threshold );
			cfg.geometry.point_cloud.threshold = std::stod( threshold );
		}
		if ( has_flag( args, "--spectral" ) )
			cfg.spectral.enabled = true;
		auto spectral_mode = get_value( args, "--spectral-mode" );
		if ( !spectral_mode.empty( ) )
			cfg.spectral.mode = spectral_mode;
		if ( has_flag( args, "--deproject" ) )
			cfg.morphology.enabled = true;
		auto morphology = get_value( args, "--morphology" );
		if ( !morphology.empty( ) )
			cfg.morphology.model_type = morphology;
		auto inclination = get_value( args, "--inclination" );
		if ( !inclination.empty( ) )
			cfg.morphology.inclination_deg = std::stod( inclination );
		auto pa = get_value( args, "--pa" );
		if ( !pa.empty( ) )
			cfg.morphology.position_angle_deg = std::stod( pa );

		nebula_pipeline pipeline( cfg );

		image image_data;
		if ( has_flag( args, "--sample" ) )
			image_data = generate_synthetic_nebula( );
		else {
			auto image_path = get_value( args, "--image" );
			if ( image_path.empty( ) ) {
				auto sample_path = std::string( "data/samples/sample_nebula.png" );
				if ( !std::filesystem::exists( sample_path ) )
					save_image( sample_path, generate_synthetic_nebula( ) );
				image_data = load_image( sample_path );
			}
			else
				image_data = load_image( image_path );
		}

		if ( command == "export" ) {
			auto output = get_value( args, "--output" );
			if ( output.empty( ) ) {
				std::cerr << "export needs --output\n";
				return 1;
			}
			auto result = pipeline.process( image_data, cfg.geometry.representation, cfg.spectral.enabled, cfg.morphology.enabled );
			pipeline.export_result( result, output );
			std::cout << "Exported " << result.representation << " to " << output << '\n';
			return 0;
		}

		auto result = pipeline.process( image_data, cfg.geometry.representation, cfg.spectral.enabled, cfg.morphology.enabled );

		auto export_path = get_value( args, "--export" );
		if ( !export_path.empty( ) ) {
			pipeline.export_result( result, export_path );
			std::cout << "Exported geometry to " << export_path << '\n';
		}

		auto cinematic = get_value( args, "--cinematic" );
		if ( !cinematic.empty( ) ) {
			auto mode = get_value( args, "--cinematic-mode", "orbit" );
			pipeline.render_cinematic( result, cinematic, mode );
			std::cout << "Cinematic animation saved to " << cinematic << '\n';
			return 0;
		}

		auto screenshot = get_value( args, "--screenshot" );
		auto headless = has_flag( args, "--headless" );
		if ( !headless && screenshot.empty( ) ) {
			auto view = pipeline.build_scene( result );
			auto auto_close = get_value( args, "--view-frames" );
			auto frames = auto_close.empty( ) ? -1 : std::stoi( auto_close );
			std::cout << "Opening 3D viewer: drag = rotate, wheel = zoom, R = reset, Esc = quit\n";
			run_interactive_viewer( view, "Aether - 3D Nebula Viewer", frames );
			return 0;
		}
		if ( screenshot.empty( ) )
			screenshot = "data/outputs/render.png";
		auto fr = pipeline.render( result );
		save_frame( screenshot, fr );
		std::cout << "Screenshot saved to " << screenshot << '\n';
		return 0;
	}
	catch ( const std::exception& e ) {
		std::cerr << "Error: " << e.what( ) << '\n';
		return 1;
	}
}
