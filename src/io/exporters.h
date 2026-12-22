#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include "image.h"
#include "types.h"

namespace aether {

inline auto ensure_parent( const std::string& path ) -> void
{
	std::filesystem::path p( path );
	if ( p.has_parent_path( ) )
		std::filesystem::create_directories( p.parent_path( ) );
}

inline auto ends_with( const std::string& s, const std::string& suffix ) -> bool
{
	if ( s.size( ) < suffix.size( ) )
		return false;
	return std::equal( suffix.rbegin( ), suffix.rend( ), s.rbegin( ) );
}

inline auto export_point_cloud( const std::string& path, const point_cloud& cloud ) -> void
{
	ensure_parent( path );
	std::ofstream f( path, std::ios::binary );
	if ( !f )
		throw std::runtime_error( "Cannot write PLY: " + path );
	auto n = cloud.size( );
	f << "ply\nformat ascii 1.0\ncomment aether\n";
	f << "element vertex " << n << "\n";
	f << "property float x\nproperty float y\nproperty float z\n";
	f << "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
	for ( size_t i = 0; i < n; ++i ) {
		auto& p = cloud.points[ i ];
		auto r = ( int )std::lround( std::clamp( cloud.colors[ i * 3 ], 0.0f, 1.0f ) * 255.0f );
		auto g = ( int )std::lround( std::clamp( cloud.colors[ i * 3 + 1 ], 0.0f, 1.0f ) * 255.0f );
		auto b = ( int )std::lround( std::clamp( cloud.colors[ i * 3 + 2 ], 0.0f, 1.0f ) * 255.0f );
		f << p.x << ' ' << p.y << ' ' << p.z << ' ' << r << ' ' << g << ' ' << b << '\n';
	}
}

inline auto export_mesh( const std::string& path, const mesh& m ) -> void
{
	ensure_parent( path );
	std::ofstream f( path, std::ios::binary );
	if ( !f )
		throw std::runtime_error( "Cannot write PLY: " + path );
	auto has_rgb = m.rgb.size( ) == m.points.size( ) * 3;
	f << "ply\nformat ascii 1.0\ncomment aether\n";
	f << "element vertex " << m.points.size( ) << "\n";
	f << "property float x\nproperty float y\nproperty float z\n";
	if ( has_rgb )
		f << "property uchar red\nproperty uchar green\nproperty uchar blue\n";
	f << "element face " << m.n_triangles( ) << "\n";
	f << "property list uchar int vertex_indices\nend_header\n";
	for ( size_t i = 0; i < m.points.size( ); ++i ) {
		auto& p = m.points[ i ];
		f << p.x << ' ' << p.y << ' ' << p.z;
		if ( has_rgb )
			f << ' ' << ( int )m.rgb[ i * 3 ] << ' ' << ( int )m.rgb[ i * 3 + 1 ] << ' ' << ( int )m.rgb[ i * 3 + 2 ];
		f << '\n';
	}
	for ( size_t t = 0; t + 2 < m.triangles.size( ); t += 3 )
		f << "3 " << m.triangles[ t ] << ' ' << m.triangles[ t + 1 ] << ' ' << m.triangles[ t + 2 ] << '\n';
}

inline auto export_volume( const std::string& path, const volume& vol ) -> void
{
	ensure_parent( path );
	if ( ends_with( path, ".vti" ) ) {
		std::ofstream f( path, std::ios::binary );
		if ( !f )
			throw std::runtime_error( "Cannot write VTI: " + path );
		f << std::setprecision( 9 );
		f << "<?xml version=\"1.0\"?>\n";
		f << "<VTKFile type=\"ImageData\" version=\"1.0\" byte_order=\"LittleEndian\">\n";
		f << "  <ImageData WholeExtent=\"0 " << vol.nx - 1 << " 0 " << vol.ny - 1 << " 0 " << vol.nz - 1
		  << "\" Origin=\"" << vol.origin.x << " " << vol.origin.y << " " << vol.origin.z
		  << "\" Spacing=\"" << vol.spacing.x << " " << vol.spacing.y << " " << vol.spacing.z << "\">\n";
		f << "    <Piece Extent=\"0 " << vol.nx - 1 << " 0 " << vol.ny - 1 << " 0 " << vol.nz - 1 << "\">\n";
		f << "      <PointData Scalars=\"density\">\n";
		f << "        <DataArray type=\"Float32\" Name=\"density\" format=\"ascii\">\n";
		for ( float v : vol.density )
			f << v << ' ';
		f << "\n        </DataArray>\n";
		if ( vol.has_rgb( ) ) {
			f << "        <DataArray type=\"UInt8\" Name=\"RGB\" NumberOfComponents=\"3\" format=\"ascii\">\n";
			for ( auto v : vol.rgb )
				f << ( int )v << ' ';
			f << "\n        </DataArray>\n";
		}
		f << "      </PointData>\n";
		f << "    </Piece>\n  </ImageData>\n</VTKFile>\n";
		return;
	}

	std::ofstream f( path, std::ios::binary );
	if ( !f )
		throw std::runtime_error( "Cannot write VTK: " + path );
	f << std::setprecision( 9 );
	f << "# vtk DataFile Version 3.0\n";
	f << "aether\nASCII\nDATASET STRUCTURED_POINTS\n";
	f << "DIMENSIONS " << vol.nx << ' ' << vol.ny << ' ' << vol.nz << '\n';
	f << "ORIGIN " << vol.origin.x << ' ' << vol.origin.y << ' ' << vol.origin.z << '\n';
	f << "SPACING " << vol.spacing.x << ' ' << vol.spacing.y << ' ' << vol.spacing.z << '\n';
	f << "POINT_DATA " << vol.density.size( ) << '\n';
	f << "SCALARS density float 1\nLOOKUP_TABLE default\n";
	for ( float v : vol.density )
		f << v << '\n';
	if ( vol.has_rgb( ) ) {
		f << "SCALARS rgb unsigned_char 3\nLOOKUP_TABLE default\n";
		for ( size_t i = 0; i < vol.density.size( ); ++i )
			f << ( int )vol.rgb[ i * 3 ] << ' ' << ( int )vol.rgb[ i * 3 + 1 ] << ' ' << ( int )vol.rgb[ i * 3 + 2 ] << '\n';
	}
}

inline auto export_depth_map( const std::string& path, const image& depth ) -> void
{
	ensure_parent( path );
	if ( ends_with( path, ".npy" ) ) {
		std::string header = "{'descr': '<f4', 'fortran_order': False, 'shape': (" +
							 std::to_string( depth.height ) + ", " + std::to_string( depth.width ) + "), }";
		size_t pad = 64 - ( ( 10 + header.size( ) + 1 ) % 64 );
		if ( pad == 64 )
			pad = 0;
		header.append( pad, ' ' );
		header.push_back( '\n' );
		std::ofstream f( path, std::ios::binary );
		f.write( "\x93NUMPY", 6 );
		uint8_t major = 1, minor = 0;
		f.write( ( const char* )&major, 1 );
		f.write( ( const char* )&minor, 1 );
		uint16_t hlen = ( uint16_t )header.size( );
		f.write( ( const char* )&hlen, 2 );
		f.write( header.data( ), ( std::streamsize )header.size( ) );
		f.write( ( const char* )depth.data.data( ), ( std::streamsize )( depth.data.size( ) * sizeof( float ) ) );
		return;
	}
	std::vector< uint8_t > buf( depth.pixel_count( ) );
	for ( size_t i = 0; i < buf.size( ); ++i )
		buf[ i ] = ( uint8_t )std::lround( std::clamp( depth.data[ i ], 0.0f, 1.0f ) * 255.0f );
	save_png( path, depth.width, depth.height, buf.data( ), 1 );
}

}  // namespace aether
