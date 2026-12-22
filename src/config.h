#pragma once
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace aether {

struct depth_config {
	std::string model_type = "hybrid";
	bool invert = false;
	bool normalize = true;
	double astronomical_radial_weight = 0.4;
	double astronomical_power = 1.5;
};

struct point_cloud_config {
	double depth_scale = 50.0;
	int subsample_step = 1;
	double threshold = 0.05;
	bool remove_star_outliers = true;
};

struct mesh_config {
	double depth_scale = 40.0;
	double resolution_scale = 0.5;
	int smooth_iterations = 15;
	bool double_sided = true;
	double threshold = 0.03;
	bool remove_star_outliers = true;
	bool close_mesh = true;
	bool taper_edges = true;
};

struct volume_config {
	int depth_layers = 48;
	double thickness_factor = 1.0;
	double gaussian_sigma = 1.8;
};

struct geometry_config {
	std::string representation = "point_cloud";
	point_cloud_config point_cloud;
	mesh_config mesh;
	volume_config volume;
};

struct starfield_config {
	bool enabled = true;
	int num_stars = 1200;
	double spread = 300.0;
};

struct rendering_config {
	std::string background_color = "black";
	std::string colormap = "plasma";
	bool show_axes = true;
	double point_size = 2.5;
	std::string opacity_curve = "sigmoid";
	starfield_config starfield;
};

struct export_config {
	std::string output_dir = "data/outputs";
	std::string format = "ply";
};

struct spectral_config {
	bool enabled = false;
	std::string mode = "natural_rgb";
	double filter_sigma = 1.0;
	double oiii_radius = 0.65;
	double ha_radius = 1.00;
	double sii_radius = 1.25;
};

struct morphology_config {
	bool enabled = false;
	std::string model_type = "bipolar";
	double inclination_deg = 45.0;
	double position_angle_deg = 0.0;
	int num_points = 40000;
	int grid_size = 64;
};

struct aether_config {
	std::string device = "auto";
	depth_config depth;
	geometry_config geometry;
	spectral_config spectral;
	morphology_config morphology;
	rendering_config rendering;
	export_config export_cfg;
};

inline auto trim_str( const std::string& s ) -> std::string
{
	auto a = s.find_first_not_of( " \t\r\n" );
	if ( a == std::string::npos )
		return "";
	auto b = s.find_last_not_of( " \t\r\n" );
	return s.substr( a, b - a + 1 );
}

inline auto strip_quotes( std::string s ) -> std::string
{
	if ( s.size( ) >= 2 && ( ( s.front( ) == '"' && s.back( ) == '"' ) || ( s.front( ) == '\'' && s.back( ) == '\'' ) ) )
		return s.substr( 1, s.size( ) - 2 );
	return s;
}

// Minimal YAML subset parser: nested mappings of scalar values only.
inline auto parse_simple_yaml( const std::string& path ) -> std::map< std::string, std::string >
{
	std::map< std::string, std::string > out;
	std::ifstream f( path );
	if ( !f )
		return out;

	std::vector< std::pair< int, std::string > > stack;
	std::string line;
	while ( std::getline( f, line ) ) {
		auto hash = line.find( '#' );
		if ( hash != std::string::npos )
			line = line.substr( 0, hash );
		if ( trim_str( line ).empty( ) )
			continue;

		int indent = 0;
		while ( indent < ( int )line.size( ) && line[ indent ] == ' ' )
			indent++;
		auto content = trim_str( line );
		auto colon = content.find( ':' );
		if ( colon == std::string::npos )
			continue;
		auto key = trim_str( content.substr( 0, colon ) );
		auto value = trim_str( content.substr( colon + 1 ) );

		while ( !stack.empty( ) && stack.back( ).first >= indent )
			stack.pop_back( );

		std::string prefix;
		for ( auto& p : stack )
			prefix += p.second + ".";

		if ( value.empty( ) )
			stack.push_back( { indent, key } );
		else
			out[ prefix + key ] = strip_quotes( value );
	}
	return out;
}

inline auto cfg_bool( const std::map< std::string, std::string >& m, const std::string& k, bool def ) -> bool
{
	auto it = m.find( k );
	if ( it == m.end( ) )
		return def;
	auto v = it->second;
	for ( auto& c : v )
		c = ( char )std::tolower( ( unsigned char )c );
	return v == "true" || v == "1" || v == "yes" || v == "on";
}

inline auto cfg_double( const std::map< std::string, std::string >& m, const std::string& k, double def ) -> double
{
	auto it = m.find( k );
	if ( it == m.end( ) )
		return def;
	try { return std::stod( it->second ); } catch ( ... ) { return def; }
}

inline auto cfg_int( const std::map< std::string, std::string >& m, const std::string& k, int def ) -> int
{
	auto it = m.find( k );
	if ( it == m.end( ) )
		return def;
	try { return std::stoi( it->second ); } catch ( ... ) { return def; }
}

inline auto cfg_str( const std::map< std::string, std::string >& m, const std::string& k, const std::string& def ) -> std::string
{
	auto it = m.find( k );
	return it == m.end( ) ? def : it->second;
}

inline auto load_config( const std::string& config_path = "config/default.yaml" ) -> aether_config
{
	aether_config c;
	auto path = config_path.empty( ) ? std::string( "config/default.yaml" ) : config_path;
	if ( !std::filesystem::exists( path ) )
		return c;
	auto m = parse_simple_yaml( path );

	c.device = cfg_str( m, "device", c.device );

	c.depth.model_type = cfg_str( m, "depth.model_type", c.depth.model_type );
	c.depth.invert = cfg_bool( m, "depth.invert", c.depth.invert );
	c.depth.normalize = cfg_bool( m, "depth.normalize", c.depth.normalize );
	c.depth.astronomical_radial_weight = cfg_double( m, "depth.astronomical_radial_weight", c.depth.astronomical_radial_weight );
	c.depth.astronomical_power = cfg_double( m, "depth.astronomical_power", c.depth.astronomical_power );

	c.geometry.representation = cfg_str( m, "geometry.representation", c.geometry.representation );
	c.geometry.point_cloud.depth_scale = cfg_double( m, "geometry.point_cloud.depth_scale", c.geometry.point_cloud.depth_scale );
	c.geometry.point_cloud.subsample_step = cfg_int( m, "geometry.point_cloud.subsample_step", c.geometry.point_cloud.subsample_step );
	c.geometry.point_cloud.threshold = cfg_double( m, "geometry.point_cloud.threshold", c.geometry.point_cloud.threshold );
	c.geometry.point_cloud.remove_star_outliers = cfg_bool( m, "geometry.point_cloud.remove_star_outliers", c.geometry.point_cloud.remove_star_outliers );

	c.geometry.mesh.depth_scale = cfg_double( m, "geometry.mesh.depth_scale", c.geometry.mesh.depth_scale );
	c.geometry.mesh.resolution_scale = cfg_double( m, "geometry.mesh.resolution_scale", c.geometry.mesh.resolution_scale );
	c.geometry.mesh.smooth_iterations = cfg_int( m, "geometry.mesh.smooth_iterations", c.geometry.mesh.smooth_iterations );
	c.geometry.mesh.double_sided = cfg_bool( m, "geometry.mesh.double_sided", c.geometry.mesh.double_sided );
	c.geometry.mesh.threshold = cfg_double( m, "geometry.mesh.threshold", c.geometry.mesh.threshold );
	c.geometry.mesh.remove_star_outliers = cfg_bool( m, "geometry.mesh.remove_star_outliers", c.geometry.mesh.remove_star_outliers );
	c.geometry.mesh.close_mesh = cfg_bool( m, "geometry.mesh.close_mesh", c.geometry.mesh.close_mesh );
	c.geometry.mesh.taper_edges = cfg_bool( m, "geometry.mesh.taper_edges", c.geometry.mesh.taper_edges );

	c.geometry.volume.depth_layers = cfg_int( m, "geometry.volume.depth_layers", c.geometry.volume.depth_layers );
	c.geometry.volume.thickness_factor = cfg_double( m, "geometry.volume.thickness_factor", c.geometry.volume.thickness_factor );
	c.geometry.volume.gaussian_sigma = cfg_double( m, "geometry.volume.gaussian_sigma", c.geometry.volume.gaussian_sigma );

	c.rendering.background_color = cfg_str( m, "rendering.background_color", c.rendering.background_color );
	c.rendering.colormap = cfg_str( m, "rendering.colormap", c.rendering.colormap );
	c.rendering.show_axes = cfg_bool( m, "rendering.show_axes", c.rendering.show_axes );
	c.rendering.point_size = cfg_double( m, "rendering.point_size", c.rendering.point_size );
	c.rendering.opacity_curve = cfg_str( m, "rendering.opacity_curve", c.rendering.opacity_curve );
	c.rendering.starfield.enabled = cfg_bool( m, "rendering.starfield.enabled", c.rendering.starfield.enabled );
	c.rendering.starfield.num_stars = cfg_int( m, "rendering.starfield.num_stars", c.rendering.starfield.num_stars );
	c.rendering.starfield.spread = cfg_double( m, "rendering.starfield.spread", c.rendering.starfield.spread );

	c.spectral.enabled = cfg_bool( m, "spectral.enabled", c.spectral.enabled );
	c.spectral.mode = cfg_str( m, "spectral.mode", c.spectral.mode );
	c.spectral.filter_sigma = cfg_double( m, "spectral.filter_sigma", c.spectral.filter_sigma );
	c.spectral.oiii_radius = cfg_double( m, "spectral.oiii_radius", c.spectral.oiii_radius );
	c.spectral.ha_radius = cfg_double( m, "spectral.ha_radius", c.spectral.ha_radius );
	c.spectral.sii_radius = cfg_double( m, "spectral.sii_radius", c.spectral.sii_radius );

	c.morphology.enabled = cfg_bool( m, "morphology.enabled", c.morphology.enabled );
	c.morphology.model_type = cfg_str( m, "morphology.model_type", c.morphology.model_type );
	c.morphology.inclination_deg = cfg_double( m, "morphology.inclination_deg", c.morphology.inclination_deg );
	c.morphology.position_angle_deg = cfg_double( m, "morphology.position_angle_deg", c.morphology.position_angle_deg );
	c.morphology.num_points = cfg_int( m, "morphology.num_points", c.morphology.num_points );
	c.morphology.grid_size = cfg_int( m, "morphology.grid_size", c.morphology.grid_size );

	c.export_cfg.output_dir = cfg_str( m, "export.output_dir", c.export_cfg.output_dir );
	c.export_cfg.format = cfg_str( m, "export.format", c.export_cfg.format );
	return c;
}

inline auto find_midas_model_path( ) -> std::string
{
	if ( const char* env = std::getenv( "AETHER_MIDAS_ONNX" ) ) {
		if ( std::filesystem::exists( env ) )
			return env;
		if ( std::filesystem::exists( std::string( env ) + ".onnx" ) )
			return std::string( env ) + ".onnx";
	}

	const char* candidates[ ] = {
		"models/midas_v21_small_256.onnx",
		"../models/midas_v21_small_256.onnx",
		"../../models/midas_v21_small_256.onnx",
	};
	for ( const char* p : candidates ) {
		if ( std::filesystem::exists( p ) )
			return p;
	}
	return "";
}

}  // namespace aether
