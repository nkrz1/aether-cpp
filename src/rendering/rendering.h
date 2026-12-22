#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "image.h"
#include "morphology.h"
#include "types.h"

namespace aether {

struct frame {
	int width = 0;
	int height = 0;
	std::vector< uint8_t > rgb;
};

inline auto parse_color( const std::string& name ) -> vec3
{
	if ( name == "white" )
		return { 1, 1, 1 };
	if ( name == "black" || name.empty( ) )
		return { 0, 0, 0 };
	if ( name.size( ) == 7 && name[ 0 ] == '#' ) {
		auto hex = [ & ]( int off ) {
			return ( float )std::stoi( name.substr( off, 2 ), nullptr, 16 ) / 255.0f;
		};
		return { hex( 1 ), hex( 3 ), hex( 5 ) };
	}
	return { 0, 0, 0 };
}

struct palette_stop {
	float t;
	float r, g, b;
};

inline auto colormap_rgb( const std::string& name, float t ) -> vec3
{
	t = std::clamp( t, 0.0f, 1.0f );
	std::vector< palette_stop > stops;
	if ( name == "inferno" ) {
		stops = { { 0.0f, 0.0f, 0.0f, 0.16f }, { 0.25f, 0.34f, 0.04f, 0.35f }, { 0.5f, 0.74f, 0.21f, 0.16f },
				  { 0.75f, 0.98f, 0.62f, 0.13f }, { 1.0f, 0.99f, 0.99f, 0.65f } };
	}
	else if ( name == "magma" ) {
		stops = { { 0.0f, 0.0f, 0.0f, 0.16f }, { 0.25f, 0.32f, 0.07f, 0.45f }, { 0.5f, 0.72f, 0.21f, 0.48f },
				  { 0.75f, 0.99f, 0.55f, 0.45f }, { 1.0f, 0.98f, 0.99f, 0.75f } };
	}
	else if ( name == "viridis" ) {
		stops = { { 0.0f, 0.27f, 0.01f, 0.33f }, { 0.25f, 0.23f, 0.32f, 0.55f }, { 0.5f, 0.13f, 0.57f, 0.55f },
				  { 0.75f, 0.37f, 0.78f, 0.39f }, { 1.0f, 0.99f, 0.91f, 0.14f } };
	}
	else if ( name == "gist_heat" ) {
		stops = { { 0.0f, 0.0f, 0.0f, 0.0f }, { 0.35f, 0.75f, 0.0f, 0.0f }, { 0.65f, 1.0f, 0.75f, 0.0f }, { 1.0f, 1.0f, 1.0f, 1.0f } };
	}
	else if ( name == "coolwarm" ) {
		stops = { { 0.0f, 0.23f, 0.30f, 0.75f }, { 0.5f, 0.86f, 0.86f, 0.86f }, { 1.0f, 0.71f, 0.02f, 0.15f } };
	}
	else if ( name == "turbo" ) {
		stops = { { 0.0f, 0.19f, 0.07f, 0.23f }, { 0.25f, 0.07f, 0.65f, 0.88f }, { 0.5f, 0.63f, 0.88f, 0.11f },
				  { 0.75f, 0.98f, 0.36f, 0.02f }, { 1.0f, 0.48f, 0.02f, 0.01f } };
	}
	else {
		// plasma
		stops = { { 0.0f, 0.05f, 0.03f, 0.53f }, { 0.25f, 0.42f, 0.0f, 0.66f }, { 0.5f, 0.80f, 0.28f, 0.47f },
				  { 0.75f, 0.97f, 0.58f, 0.25f }, { 1.0f, 0.94f, 0.98f, 0.13f } };
	}
	for ( size_t i = 0; i + 1 < stops.size( ); ++i ) {
		if ( t <= stops[ i + 1 ].t ) {
			auto u = ( t - stops[ i ].t ) / std::max( 1e-6f, stops[ i + 1 ].t - stops[ i ].t );
			return { stops[ i ].r + ( stops[ i + 1 ].r - stops[ i ].r ) * u,
					 stops[ i ].g + ( stops[ i + 1 ].g - stops[ i ].g ) * u,
					 stops[ i ].b + ( stops[ i + 1 ].b - stops[ i ].b ) * u };
		}
	}
	auto& last = stops.back( );
	return { last.r, last.g, last.b };
}

struct scene_view {
	enum class kind { point_cloud, mesh, volume, shells };
	kind type = kind::point_cloud;
	const point_cloud* cloud = nullptr;
	const mesh* mesh_data = nullptr;
	const volume* vol = nullptr;
	const std::map< std::string, mesh >* shells = nullptr;
	bool add_stars = true;
	float star_spread = 400.0f;
	std::string background = "black";
	std::string colormap = "plasma";
	float point_size = 2.5f;
	int width = 1024;
	int height = 768;
};

inline auto scene_bounds( const scene_view& view ) -> std::array< float, 6 >
{
	std::array< float, 6 > b{ 1e30f, -1e30f, 1e30f, -1e30f, 1e30f, -1e30f };
	auto add = [ & ]( const vec3& p ) {
		b[ 0 ] = std::min( b[ 0 ], p.x ); b[ 1 ] = std::max( b[ 1 ], p.x );
		b[ 2 ] = std::min( b[ 2 ], p.y ); b[ 3 ] = std::max( b[ 3 ], p.y );
		b[ 4 ] = std::min( b[ 4 ], p.z ); b[ 5 ] = std::max( b[ 5 ], p.z );
	};
	if ( view.type == scene_view::kind::point_cloud && view.cloud ) {
		for ( auto& p : view.cloud->points )
			add( p );
	}
	else if ( view.type == scene_view::kind::mesh && view.mesh_data ) {
		for ( auto& p : view.mesh_data->points )
			add( p );
	}
	else if ( view.type == scene_view::kind::shells && view.shells ) {
		for ( auto& kv : *view.shells ) {
			for ( auto& p : kv.second.points )
				add( p );
		}
	}
	else if ( view.type == scene_view::kind::volume && view.vol ) {
		auto& v = *view.vol;
		add( { v.origin.x, v.origin.y, v.origin.z } );
		add( { v.origin.x + v.nx * v.spacing.x, v.origin.y + v.ny * v.spacing.y, v.origin.z + v.nz * v.spacing.z } );
	}
	if ( b[ 0 ] > b[ 1 ] ) {
		b = { -1, 1, -1, 1, -1, 1 };
	}
	return b;
}

inline auto default_camera( const scene_view& view ) -> camera_pose
{
	auto b = scene_bounds( view );
	auto center = vec3{ ( b[ 0 ] + b[ 1 ] ) * 0.5f, ( b[ 2 ] + b[ 3 ] ) * 0.5f, ( b[ 4 ] + b[ 5 ] ) * 0.5f };
	auto max_dim = std::max( { b[ 1 ] - b[ 0 ], b[ 3 ] - b[ 2 ], b[ 5 ] - b[ 4 ], 1.0f } );
	auto cam_dist = max_dim * 1.6f;
	return { { center.x + cam_dist * 0.65f, center.y - cam_dist * 0.85f, center.z + cam_dist * 0.65f },
			 center, { 0, 0, 1 } };
}

struct view_transform {
	vec3 pos, forward, right, up;
	float tan_half = 0.267949f;
	float aspect = 1.3333f;
	int width = 1024, height = 768;

	auto init( const camera_pose& cam, int w, int h ) -> void
	{
		width = w;
		height = h;
		pos = cam.position;
		forward = normalize( cam.focal - cam.position );
		right = normalize( cross( forward, cam.up ) );
		up = normalize( cross( right, forward ) );
		tan_half = std::tan( 30.0f * 0.5f * 3.14159265358979323846f / 180.0f );
		aspect = ( float )w / ( float )std::max( 1, h );
	}

	auto project( const vec3& p, float& sx, float& sy, float& cz ) const -> bool
	{
		auto d = p - pos;
		cz = dot( d, forward );
		if ( !( cz > 1e-3f ) || !std::isfinite( cz ) )
			return false;
		auto cx = dot( d, right );
		auto cy = dot( d, up );
		auto px = cx / ( cz * tan_half * aspect );
		auto py = cy / ( cz * tan_half );
		sx = ( px * 0.5f + 0.5f ) * ( float )width;
		sy = ( 1.0f - ( py * 0.5f + 0.5f ) ) * ( float )height;
		if ( !std::isfinite( sx ) || !std::isfinite( sy ) )
			return false;
		const float margin = 4096.0f;
		if ( sx < -margin || sx > ( float )width + margin || sy < -margin || sy > ( float )height + margin )
			return false;
		return true;
	}
};

struct raster {
	int w = 0, h = 0;
	std::vector< float > rgb;
	std::vector< float > zbuf;
	vec3 bg{ 0, 0, 0 };

	auto init( int width, int height, const vec3& background ) -> void
	{
		w = width;
		h = height;
		bg = background;
		rgb.assign( ( size_t )w * h * 3, 0.0f );
		zbuf.assign( ( size_t )w * h, 1e30f );
		for ( size_t i = 0; i < ( size_t )w * h; ++i ) {
			rgb[ i * 3 ] = bg.x;
			rgb[ i * 3 + 1 ] = bg.y;
			rgb[ i * 3 + 2 ] = bg.z;
		}
	}

	auto blend_pixel( int x, int y, const vec3& c, float alpha ) -> void
	{
		if ( x < 0 || y < 0 || x >= w || y >= h )
			return;
		auto idx = ( size_t )y * w + x;
		rgb[ idx * 3 ] = rgb[ idx * 3 ] * ( 1 - alpha ) + c.x * alpha;
		rgb[ idx * 3 + 1 ] = rgb[ idx * 3 + 1 ] * ( 1 - alpha ) + c.y * alpha;
		rgb[ idx * 3 + 2 ] = rgb[ idx * 3 + 2 ] * ( 1 - alpha ) + c.z * alpha;
	}

	auto write_pixel( int x, int y, const vec3& c ) -> void
	{
		if ( x < 0 || y < 0 || x >= w || y >= h )
			return;
		auto idx = ( size_t )y * w + x;
		rgb[ idx * 3 ] = c.x;
		rgb[ idx * 3 + 1 ] = c.y;
		rgb[ idx * 3 + 2 ] = c.z;
	}

	auto to_frame( ) const -> frame
	{
		frame out;
		out.width = w;
		out.height = h;
		out.rgb.resize( ( size_t )w * h * 3 );
		for ( size_t i = 0; i < out.rgb.size( ); ++i )
			out.rgb[ i ] = ( uint8_t )std::lround( std::clamp( rgb[ i ], 0.0f, 1.0f ) * 255.0f );
		return out;
	}
};

inline auto star_points( int num_stars, float spread ) -> std::vector< std::pair< vec3, float > >
{
	std::mt19937 rng( 42 );
	std::uniform_real_distribution< float > uni( -spread, spread );
	std::uniform_real_distribution< float > bright( 0.5f, 1.0f );
	std::vector< std::pair< vec3, float > > stars;
	for ( int i = 0; i < num_stars; ++i ) {
		vec3 p{ uni( rng ), uni( rng ), uni( rng ) };
		auto b = bright( rng );
		if ( std::sqrt( dot( p, p ) ) > spread * 0.4f )
			stars.push_back( { p, b } );
	}
	return stars;
}

inline auto draw_points( raster& fb, const view_transform& vt, const std::vector< vec3 >& pts,
						 const std::vector< vec3 >& cols, const std::vector< float >& alphas, float point_size,
						 bool z_test, bool z_write ) -> void
{
	int radius = std::max( 1, ( int )std::lround( point_size * 0.5f ) );
	for ( size_t i = 0; i < pts.size( ); ++i ) {
		float sx, sy, cz;
		if ( !vt.project( pts[ i ], sx, sy, cz ) )
			continue;
		if ( cz > 30000.0f )
			continue;
		int cx = ( int )std::lround( sx ), cy = ( int )std::lround( sy );
		auto col = cols[ i ];
		for ( int dy = -radius + 1; dy < radius; ++dy ) {
			for ( int dx = -radius + 1; dx < radius; ++dx ) {
				int x = cx + dx, y = cy + dy;
				if ( x < 0 || y < 0 || x >= fb.w || y >= fb.h )
					continue;
				auto idx = ( size_t )y * fb.w + x;
				if ( z_test && cz >= fb.zbuf[ idx ] )
					continue;
				if ( alphas.empty( ) || alphas[ i ] >= 1.0f ) {
					if ( z_write ) {
						fb.zbuf[ idx ] = cz;
						fb.write_pixel( x, y, col );
					}
					else
						fb.blend_pixel( x, y, col, 1.0f );
				}
				else
					fb.blend_pixel( x, y, col, alphas[ i ] );
			}
		}
	}
}

inline auto draw_mesh( raster& fb, const view_transform& vt, const mesh& m, float alpha = 1.0f ) -> void
{
	auto has_rgb = m.rgb.size( ) == m.points.size( ) * 3;
	vec3 light = normalize( vec3{ 0.4f, -0.6f, 0.8f } );
	for ( size_t t = 0; t + 2 < m.triangles.size( ); t += 3 ) {
		int ia = m.triangles[ t ], ib = m.triangles[ t + 1 ], ic = m.triangles[ t + 2 ];
		auto& pa = m.points[ ia ];
		auto& pb = m.points[ ib ];
		auto& pc = m.points[ ic ];
		float ax, ay, az, bx, by, bz, cx, cy, cz;
		if ( !vt.project( pa, ax, ay, az ) || !vt.project( pb, bx, by, bz ) || !vt.project( pc, cx, cy, cz ) )
			continue;
		auto normal = normalize( cross( pb - pa, pc - pa ) );
		auto ndl = std::fabs( dot( normal, light ) );
		auto shade = 0.35f + 0.65f * ndl;
		vec3 ca{ 1, 1, 1 }, cb{ 1, 1, 1 }, cc{ 1, 1, 1 };
		if ( has_rgb ) {
			ca = { m.rgb[ ia * 3 ] / 255.0f * shade, m.rgb[ ia * 3 + 1 ] / 255.0f * shade, m.rgb[ ia * 3 + 2 ] / 255.0f * shade };
			cb = { m.rgb[ ib * 3 ] / 255.0f * shade, m.rgb[ ib * 3 + 1 ] / 255.0f * shade, m.rgb[ ib * 3 + 2 ] / 255.0f * shade };
			cc = { m.rgb[ ic * 3 ] / 255.0f * shade, m.rgb[ ic * 3 + 1 ] / 255.0f * shade, m.rgb[ ic * 3 + 2 ] / 255.0f * shade };
		}
		else {
			ca = cb = cc = { shade, shade, shade };
		}

		int min_x = ( int )std::floor( std::min( { ax, bx, cx } ) );
		int max_x = ( int )std::ceil( std::max( { ax, bx, cx } ) );
		int min_y = ( int )std::floor( std::min( { ay, by, cy } ) );
		int max_y = ( int )std::ceil( std::max( { ay, by, cy } ) );
		min_x = std::max( 0, min_x ); max_x = std::min( fb.w - 1, max_x );
		min_y = std::max( 0, min_y ); max_y = std::min( fb.h - 1, max_y );

		float denom = ( by - cy ) * ( ax - cx ) + ( cx - bx ) * ( ay - cy );
		if ( std::fabs( denom ) < 1e-8f )
			continue;

		for ( int y = min_y; y <= max_y; ++y ) {
			for ( int x = min_x; x <= max_x; ++x ) {
				float px = x + 0.5f, py = y + 0.5f;
				float w0 = ( ( by - cy ) * ( px - cx ) + ( cx - bx ) * ( py - cy ) ) / denom;
				float w1 = ( ( cy - ay ) * ( px - cx ) + ( ax - cx ) * ( py - cy ) ) / denom;
				float w2 = 1.0f - w0 - w1;
				if ( w0 < -1e-4f || w1 < -1e-4f || w2 < -1e-4f )
					continue;
				float z = w0 * az + w1 * bz + w2 * cz;
				auto idx = ( size_t )y * fb.w + x;
				if ( z >= fb.zbuf[ idx ] )
					continue;
				vec3 col{ ca.x * w0 + cb.x * w1 + cc.x * w2,
						  ca.y * w0 + cb.y * w1 + cc.y * w2,
						  ca.z * w0 + cb.z * w1 + cc.z * w2 };
				if ( alpha >= 1.0f ) {
					fb.zbuf[ idx ] = z;
					fb.write_pixel( x, y, col );
				}
				else
					fb.blend_pixel( x, y, col, alpha );
			}
		}
	}
}

inline auto render_scene( const scene_view& view, const camera_pose& cam ) -> frame
{
	raster fb;
	fb.init( view.width, view.height, parse_color( view.background ) );
	view_transform vt;
	vt.init( cam, view.width, view.height );

	if ( view.add_stars ) {
		auto stars = star_points( 1200, view.star_spread );
		std::vector< vec3 > pts, cols;
		std::vector< float > alphas;
		pts.reserve( stars.size( ) );
		cols.reserve( stars.size( ) );
		alphas.reserve( stars.size( ) );
		for ( auto& s : stars ) {
			pts.push_back( s.first );
			cols.push_back( { s.second, s.second, s.second } );
			alphas.push_back( 1.0f );
		}
		draw_points( fb, vt, pts, cols, alphas, 1.5f, true, true );
	}

	if ( view.type == scene_view::kind::point_cloud && view.cloud ) {
		auto& c = *view.cloud;
		std::vector< vec3 > pts = c.points;
		std::vector< vec3 > cols;
		cols.reserve( c.points.size( ) );
		for ( size_t i = 0; i < c.points.size( ); ++i ) {
			cols.push_back( { c.colors[ i * 3 ], c.colors[ i * 3 + 1 ], c.colors[ i * 3 + 2 ] } );
		}
		draw_points( fb, vt, pts, cols, std::vector< float >( ), view.point_size, true, true );
	}
	else if ( view.type == scene_view::kind::mesh && view.mesh_data ) {
		draw_mesh( fb, vt, *view.mesh_data, 1.0f );
	}
	else if ( view.type == scene_view::kind::shells && view.shells ) {
		std::map< std::string, float > opacities = { { "oiii", 0.85f }, { "ha", 0.55f }, { "sii", 0.35f } };
		// Draw outer shells first.
		for ( auto& name : { std::string( "sii" ), std::string( "ha" ), std::string( "oiii" ) } ) {
			auto it = view.shells->find( name );
			if ( it == view.shells->end( ) )
				continue;
			draw_mesh( fb, vt, it->second, opacities[ name ] );
		}
	}
	else if ( view.type == scene_view::kind::volume && view.vol ) {
		auto& v = *view.vol;
		float max_density = 0.0f;
		for ( float d : v.density )
			max_density = std::max( max_density, d );
		struct splat {
			float sx, sy, cz;
			vec3 col;
			float alpha;
		};
		std::vector< splat > splats;
		auto threshold = max_density * 0.02f;
		for ( int z = 0; z < v.nz; ++z ) {
			for ( int y = 0; y < v.ny; ++y ) {
				for ( int x = 0; x < v.nx; ++x ) {
					auto d = v.at( x, y, z );
					if ( d <= threshold )
						continue;
					vec3 p{ v.origin.x + x * v.spacing.x, v.origin.y + y * v.spacing.y, v.origin.z + z * v.spacing.z };
					float sx, sy, cz;
					if ( !vt.project( p, sx, sy, cz ) )
						continue;
					vec3 col;
					if ( v.has_rgb( ) ) {
						size_t idx = ( ( size_t )z * v.ny + y ) * v.nx + x;
						col = { v.rgb[ idx * 3 ] / 255.0f, v.rgb[ idx * 3 + 1 ] / 255.0f, v.rgb[ idx * 3 + 2 ] / 255.0f };
					}
					else
						col = colormap_rgb( view.colormap, d / std::max( 1e-6f, max_density ) );
					float alpha = std::clamp( d / std::max( 1e-6f, max_density ) * 0.35f, 0.02f, 0.5f );
					splats.push_back( { sx, sy, cz, col, alpha } );
				}
			}
		}
		std::sort( splats.begin( ), splats.end( ), []( const splat& a, const splat& b ) { return a.cz > b.cz; } );
		const int radius = 2;
		for ( auto& s : splats ) {
			int cx = ( int )std::lround( s.sx ), cy = ( int )std::lround( s.sy );
			for ( int dy = -radius + 1; dy < radius; ++dy ) {
				for ( int dx = -radius + 1; dx < radius; ++dx )
					fb.blend_pixel( cx + dx, cy + dy, s.col, s.alpha );
			}
		}
	}

	auto out = fb.to_frame( );
	return out;
}

inline auto gif_lzw_subblocks( const std::vector< uint8_t >& indices ) -> std::vector< uint8_t >
{
	std::vector< uint8_t > bytes;
	uint32_t bit_buf = 0;
	int bit_count = 0;
	auto emit = [ & ]( int code, int code_size ) {
		bit_buf |= ( uint32_t )code << bit_count;
		bit_count += code_size;
		while ( bit_count >= 8 ) {
			bytes.push_back( ( uint8_t )( bit_buf & 0xFF ) );
			bit_buf >>= 8;
			bit_count -= 8;
		}
	};

	std::map< uint32_t, int > dict;
	int code_size = 9;
	int next_code = 258;
	emit( 256, code_size );
	if ( !indices.empty( ) ) {
		int prefix = indices[ 0 ];
		for ( size_t i = 1; i < indices.size( ); ++i ) {
			int c = indices[ i ];
			uint32_t key = ( ( uint32_t )prefix << 8 ) | ( uint32_t )c;
			auto it = dict.find( key );
			if ( it != dict.end( ) ) {
				prefix = it->second;
				continue;
			}
			emit( prefix, code_size );
			if ( next_code < 4096 ) {
				dict[ key ] = next_code++;
				if ( next_code > ( 1 << code_size ) && code_size < 12 )
					code_size++;
			}
			else {
				emit( 256, 12 );
				dict.clear( );
				code_size = 9;
				next_code = 258;
			}
			prefix = c;
		}
		emit( prefix, code_size );
	}
	emit( 257, code_size );
	if ( bit_count > 0 )
		bytes.push_back( ( uint8_t )( bit_buf & 0xFF ) );

	std::vector< uint8_t > out;
	for ( size_t i = 0; i < bytes.size( ); i += 255 ) {
		auto n = std::min< size_t >( 255, bytes.size( ) - i );
		out.push_back( ( uint8_t )n );
		out.insert( out.end( ), bytes.begin( ) + i, bytes.begin( ) + i + n );
	}
	out.push_back( 0 );
	return out;
}

inline auto write_gif( const std::string& path, const std::vector< frame >& frames, int fps = 24 ) -> void
{
	if ( frames.empty( ) )
		return;
	auto w = frames[ 0 ].width, h = frames[ 0 ].height;
	std::filesystem::path p( path );
	if ( p.has_parent_path( ) )
		std::filesystem::create_directories( p.parent_path( ) );
	std::ofstream f( path, std::ios::binary );
	if ( !f )
		throw std::runtime_error( "Cannot write GIF: " + path );

	auto push16 = [ & ]( int v ) { f.put( ( char )( v & 0xFF ) ); f.put( ( char )( ( v >> 8 ) & 0xFF ) ); };
	f.write( "GIF89a", 6 );
	push16( w );
	push16( h );
	f.put( ( char )0xF7 );
	f.put( ( char )0 );
	f.put( ( char )0 );
	for ( int r = 0; r < 6; ++r ) {
		for ( int g = 0; g < 6; ++g ) {
			for ( int b = 0; b < 6; ++b ) {
				f.put( ( char )( r * 51 ) );
				f.put( ( char )( g * 51 ) );
				f.put( ( char )( b * 51 ) );
			}
		}
	}
	for ( int i = 216; i < 256; ++i ) {
		f.put( ( char )0 );
		f.put( ( char )0 );
		f.put( ( char )0 );
	}

	const char loop_ext[ ] = { 0x21, ( char )0xFF, 0x0B, 'N', 'E', 'T', 'S', 'C', 'A', 'P', 'E', '2', '.', '0', 0x03, 0x01, 0x00, 0x00, 0x00 };
	f.write( loop_ext, sizeof( loop_ext ) );

	auto delay = ( int )( 100.0 / std::max( 1, fps ) );
	for ( auto& fr : frames ) {
		std::vector< uint8_t > indices( ( size_t )w * h );
		for ( size_t i = 0; i < indices.size( ); ++i ) {
			int r = ( fr.rgb[ i * 3 ] + 25 ) / 51;
			int g = ( fr.rgb[ i * 3 + 1 ] + 25 ) / 51;
			int b = ( fr.rgb[ i * 3 + 2 ] + 25 ) / 51;
			indices[ i ] = ( uint8_t )( r * 36 + g * 6 + b );
		}
		const char gce[ ] = { 0x21, ( char )0xF9, 0x04, 0x00 };
		f.write( gce, 4 );
		push16( delay );
		f.put( ( char )0 );
		f.put( ( char )0 );
		f.put( ( char )0x2C );
		push16( 0 );
		push16( 0 );
		push16( w );
		push16( h );
		f.put( ( char )0 );
		f.put( ( char )8 );
		auto sub = gif_lzw_subblocks( indices );
		f.write( ( const char* )sub.data( ), ( std::streamsize )sub.size( ) );
	}
	f.put( ( char )0x3B );
}

}  // namespace aether
