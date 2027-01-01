use crate::{
    geometry::{primitives::triangle3::Triangle3, traits::*},
    helpers::aliases::{Vec3, Vec3f},
    io::*,
    mesh::traits::TriangleMesh,
};
use std::{
    io::{self, BufReader, BufWriter, Error, ErrorKind, Read, Write},
    mem::size_of,
    ops::Index,
};

const STL_HEADER_SIZE: usize = 80;

pub struct StlReader {
    buf32: [u8; size_of::<u32>()],
}

///
/// Binary STL reader
///
impl StlReader {
    pub fn new() -> Self {
        Self {
            buf32: [0; size_of::<u32>()],
        }
    }

    fn read_face<TBuffer: Read>(
        &mut self,
        reader: &mut BufReader<TBuffer>,
    ) -> io::Result<Triangle3<f32>> {
        // A binary STL face contains a 12-byte normal, three vertices and a 2-byte attribute.
        let mut face = [0; 50];
        reader.read_exact(&mut face)?;

        let float = |i: usize| f32::from_le_bytes([face[i], face[i + 1], face[i + 2], face[i + 3]]);
        let vertex = |i| Vec3f::new(float(i), float(i + 4), float(i + 8));

        Ok(Triangle3::new(vertex(12), vertex(24), vertex(36)))
    }
}

impl MeshReader for StlReader {
    fn read_from_buffer<TBuffer, TMesh>(
        &mut self,
        reader: &mut BufReader<TBuffer>,
    ) -> Result<TMesh, ReadError>
    where
        TBuffer: Read,
        TMesh: Builder<Mesh = TMesh>,
    {
        // Read header
        let mut header = [0u8; STL_HEADER_SIZE];
        reader.read_exact(&mut header)?;

        // Read number of triangle
        reader.read_exact(&mut self.buf32)?;
        let number_of_triangles: u32 = u32::from_le_bytes(self.buf32);

        // Faces
        let mut builder = TMesh::builder_soup();
        builder.set_num_faces(number_of_triangles as usize);

        for _ in 0..number_of_triangles {
            let triangle = self.read_face(reader)?;
            builder.add_face(
                triangle.p1().cast(),
                triangle.p2().cast(),
                triangle.p3().cast(),
            )?;
        }

        Ok(builder.finish()?)
    }
}

impl Default for StlReader {
    #[inline]
    fn default() -> Self {
        Self::new()
    }
}

pub struct StlWriter;

impl StlWriter {
    pub fn new() -> Self {
        StlWriter {}
    }

    fn write_face<TBuffer: Write, TVec3: Index<usize, Output = f32>>(
        &self,
        writer: &mut BufWriter<TBuffer>,
        v1: &TVec3,
        v2: &TVec3,
        v3: &TVec3,
        normal: &TVec3,
    ) -> io::Result<()> {
        self.write_point(writer, normal)?;
        self.write_point(writer, v1)?;
        self.write_point(writer, v2)?;
        self.write_point(writer, v3)?;
        writer.write(&[0; 2])?;

        Ok(())
    }

    fn write_point<TBuffer: Write, TPoint: Index<usize, Output = f32>>(
        &self,
        writer: &mut BufWriter<TBuffer>,
        point: &TPoint,
    ) -> io::Result<()> {
        writer.write(&point[0].to_le_bytes())?;
        writer.write(&point[1].to_le_bytes())?;
        writer.write(&point[2].to_le_bytes())?;

        Ok(())
    }
}

impl MeshWriter for StlWriter {
    fn write_to_buffer<TBuffer, TMesh>(
        &self,
        mesh: &TMesh,
        writer: &mut BufWriter<TBuffer>,
    ) -> std::io::Result<()>
    where
        TBuffer: Write,
        TMesh: TriangleMesh,
    {
        let header = [0u8; STL_HEADER_SIZE];
        writer.write(&header)?;

        let faces_count = mesh.faces().count();
        if faces_count > u32::max_value() as usize {
            return Err(Error::new(ErrorKind::Other, "Mesh is too big for STL"));
        }

        writer.write(&(faces_count as u32).to_le_bytes())?;

        for [v1, v2, v3] in mesh.faces() {
            let triangle = Triangle3::new(
                Vec3::from(mesh.position(v1)),
                Vec3::from(mesh.position(v2)),
                Vec3::from(mesh.position(v3)),
            );
            let normal = triangle.get_normal().unwrap_or(Vec3::zeros()); // Write zeros for degenerate faces

            let p1 = Vec3f::new(
                triangle.p1().x.as_(),
                triangle.p1().y.as_(),
                triangle.p1().z.as_(),
            );
            let p2 = Vec3f::new(
                triangle.p2().x.as_(),
                triangle.p2().y.as_(),
                triangle.p2().z.as_(),
            );
            let p3 = Vec3f::new(
                triangle.p3().x.as_(),
                triangle.p3().y.as_(),
                triangle.p3().z.as_(),
            );
            let n = Vec3f::new(normal.x.as_(), normal.y.as_(), normal.z.as_());

            self.write_face(writer, &p1, &p2, &p3, &n)?;
        }

        writer.flush()
    }
}

impl Default for StlWriter {
    #[inline]
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::polygon_soup::data_structure::PolygonSoup;
    use std::io::Cursor;

    #[test]
    fn read_face_across_buffer_boundaries() {
        let mut bytes = vec![0; STL_HEADER_SIZE];
        bytes.extend(1u32.to_le_bytes());
        bytes.extend([0xff; 12]); // ignored normal
        for value in 1..=9 {
            bytes.extend((value as f32).to_le_bytes());
        }
        bytes.extend([1, 2]); // attribute

        let mut reader = StlReader::new();
        let mut input = BufReader::with_capacity(7, Cursor::new(&bytes));
        let mesh: PolygonSoup<f32> = reader.read_from_buffer(&mut input).unwrap();
        assert!(mesh.vertices().copied().eq([
            Vec3f::new(1., 2., 3.),
            Vec3f::new(4., 5., 6.),
            Vec3f::new(7., 8., 9.),
        ]));

        bytes.pop();
        let mut input = BufReader::new(Cursor::new(bytes));
        let err = reader
            .read_from_buffer::<_, PolygonSoup<f32>>(&mut input)
            .unwrap_err();
        assert!(matches!(err, ReadError::IO(e) if e.kind() == ErrorKind::UnexpectedEof));
    }
}
