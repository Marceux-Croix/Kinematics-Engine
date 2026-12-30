//! Packs several files into one ZIP file, because a browser saves one file for each click. The
//! files are stored as they are, without compression, so a small writer is enough.

/// Version 2.0 of the format, the first with plain stored files.
const VERSION: u16 = 20;
/// Marks names as UTF-8.
const FLAGS: u16 = 1 << 11;
/// 1 January 1980, the first day that the format knows. The true time is not known here.
const DAY: u16 = 0x21;

/// Returns a ZIP file with these names and contents.
pub fn zip(files: &[(&str, &[u8])]) -> Vec<u8> {
    let (mut bytes, mut list) = (vec![], vec![]);
    for (name, content) in files {
        let start = bytes.len() as u32;
        // The same facts stand before each file and again in the list at the end.
        let mut facts = vec![];
        for value in [VERSION, FLAGS, 0, 0, DAY] {
            facts.extend(value.to_le_bytes());
        }
        let size = content.len() as u32;
        for value in [crc32fast::hash(content), size, size] {
            facts.extend(value.to_le_bytes());
        }
        facts.extend((name.len() as u16).to_le_bytes());
        facts.extend([0; 2]);

        bytes.extend(b"PK\x03\x04");
        bytes.extend(&facts);
        bytes.extend(name.as_bytes());
        bytes.extend(*content);

        list.extend(b"PK\x01\x02");
        list.extend(VERSION.to_le_bytes());
        list.extend(&facts);
        // No comment, disk 0 and no special attributes.
        list.extend([0; 10]);
        list.extend(start.to_le_bytes());
        list.extend(name.as_bytes());
    }
    let start = bytes.len() as u32;
    let count = (files.len() as u16).to_le_bytes();
    bytes.extend(&list);
    bytes.extend(b"PK\x05\x06");
    bytes.extend([0; 4]);
    bytes.extend(count);
    bytes.extend(count);
    bytes.extend((list.len() as u32).to_le_bytes());
    bytes.extend(start.to_le_bytes());
    bytes.extend([0; 2]);
    bytes
}

#[cfg(test)]
mod tests {
    use super::*;

    fn number(bytes: &[u8]) -> usize {
        u32::from_le_bytes(bytes.try_into().unwrap()) as usize
    }

    #[test]
    fn the_list_at_the_end_leads_to_each_file() {
        let files: [(&str, &[u8]); 2] = [("machine.urdf", b"<robot/>"), ("part.stl", &[7; 134])];
        let bytes = zip(&files);
        let end = &bytes[bytes.len() - 22..];
        assert_eq!(&end[..4], b"PK\x05\x06");
        assert_eq!(end[10..12], [2, 0]);
        let mut entry = &bytes[number(&end[16..20])..];
        for (name, content) in files {
            assert_eq!(&entry[..4], b"PK\x01\x02");
            assert_eq!(number(&entry[16..20]), crc32fast::hash(content) as usize);
            let file = &bytes[number(&entry[42..46])..];
            assert_eq!(&file[..4], b"PK\x03\x04");
            assert_eq!(number(&file[18..22]), content.len());
            assert_eq!(&file[30..30 + name.len()], name.as_bytes());
            assert_eq!(&file[30 + name.len()..][..content.len()], content);
            entry = &entry[46 + name.len()..];
        }
        assert_eq!(&entry[..4], b"PK\x05\x06");
    }
}
