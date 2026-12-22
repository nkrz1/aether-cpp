#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace aether {

struct vec3 {
	float x = 0, y = 0, z = 0;

	vec3( ) = default;
	vec3( float x_, float y_, float z_ ) : x( x_ ), y( y_ ), z( z_ ) { }

	auto operator+( const vec3& o ) const -> vec3 { return { x + o.x, y + o.y, z + o.z }; }
	auto operator-( const vec3& o ) const -> vec3 { return { x - o.x, y - o.y, z - o.z }; }
	auto operator*( float s ) const -> vec3 { return { x * s, y * s, z * s }; }
};

inline auto dot( const vec3& a, const vec3& b ) -> float
{
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline auto cross( const vec3& a, const vec3& b ) -> vec3
{
	return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}

inline auto normalize( const vec3& v ) -> vec3
{
	auto l = std::sqrt( dot( v, v ) );
	if ( l < 1e-12f )
		return { 0, 0, 0 };
	return { v.x / l, v.y / l, v.z / l };
}

struct image {
	int width = 0;
	int height = 0;
	int channels = 0;
	std::vector< float > data;

	image( ) = default;
	image( int w, int h, int c, float fill = 0.0f )
		: width( w ), height( h ), channels( c ), data( ( size_t )w * h * c, fill ) { }

	auto at( int y, int x, int c = 0 ) -> float& { return data[ ( ( size_t )y * width + x ) * channels + c ]; }
	auto at( int y, int x, int c = 0 ) const -> float { return data[ ( ( size_t )y * width + x ) * channels + c ]; }
	auto empty( ) const -> bool { return width == 0 || height == 0; }
	auto pixel_count( ) const -> size_t { return ( size_t )width * height; }
};

struct point_cloud {
	std::vector< vec3 > points;
	std::vector< float > colors;
	std::vector< int > species_ids;

	auto size( ) const -> size_t { return points.size( ); }
};

struct mesh {
	std::vector< vec3 > points;
	std::vector< uint8_t > rgb;
	std::vector< vec3 > normals;
	std::vector< int > triangles;

	auto n_points( ) const -> size_t { return points.size( ); }
	auto n_triangles( ) const -> size_t { return triangles.size( ) / 3; }
};

struct volume {
	int nx = 0, ny = 0, nz = 0;
	vec3 origin{ };
	vec3 spacing{ 1, 1, 1 };
	std::vector< float > density;
	std::vector< uint8_t > rgb;

	volume( ) = default;
	volume( int x, int y, int z ) : nx( x ), ny( y ), nz( z ), density( ( size_t )x * y * z, 0.0f ) { }

	auto at( int x, int y, int z ) -> float& { return density[ ( ( size_t )z * ny + y ) * nx + x ]; }
	auto at( int x, int y, int z ) const -> float { return density[ ( ( size_t )z * ny + y ) * nx + x ]; }
	auto has_rgb( ) const -> bool { return rgb.size( ) == density.size( ) * 3; }
};

struct spectral_channels {
	image oiii, ha, sii;
};

}  // namespace aether
