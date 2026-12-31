//! Lists the cameras that Media Foundation knows, without starting them.

use crate::Listed;
use windows::{
    Win32::{
        Media::MediaFoundation::{
            IMFActivate, IMFAttributes, MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME,
            MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID,
            MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, MF_VERSION,
            MFCreateAttributes, MFEnumDeviceSources, MFSTARTUP_LITE, MFStartup,
        },
        System::Com::{COINIT_MULTITHREADED, CoInitializeEx, CoTaskMemFree},
    },
    core::{GUID, PWSTR},
};

/// Every camera with its name and symbolic link, which holds the port of a USB camera.
pub(super) fn found() -> windows::core::Result<Vec<(Listed, IMFActivate)>> {
    // SAFETY: the calls follow the documented order, and each list and string that the system
    // allocates is freed once.
    unsafe {
        // The thread may have COM already, in another mode, which also works.
        let _ = CoInitializeEx(None, COINIT_MULTITHREADED);
        MFStartup(MF_VERSION, MFSTARTUP_LITE)?;
        let mut attributes: Option<IMFAttributes> = None;
        MFCreateAttributes(&mut attributes, 1)?;
        let attributes = attributes.ok_or_else(windows::core::Error::from_thread)?;
        attributes.SetGUID(
            &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE,
            &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID,
        )?;
        let mut list: *mut Option<IMFActivate> = std::ptr::null_mut();
        let mut count = 0;
        MFEnumDeviceSources(&attributes, &mut list, &mut count)?;
        if list.is_null() {
            return Ok(vec![]);
        }
        let entries = std::slice::from_raw_parts_mut(list, count as usize);
        let found = entries
            .iter_mut()
            .filter_map(Option::take)
            .map(|activate| {
                let listed = Listed {
                    name: text(&activate, &MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME)?,
                    id: text(
                        &activate,
                        &MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK,
                    )?,
                };
                Ok((listed, activate))
            })
            .collect();
        CoTaskMemFree(Some(list.cast()));
        found
    }
}

fn text(activate: &IMFActivate, key: &GUID) -> windows::core::Result<String> {
    let mut value = PWSTR::null();
    let mut length = 0;
    // SAFETY: the string is read before it is freed.
    unsafe {
        activate.GetAllocatedString(key, &mut value, &mut length)?;
        let text = String::from_utf16_lossy(std::slice::from_raw_parts(value.0, length as usize));
        CoTaskMemFree(Some(value.0.cast_const().cast()));
        Ok(text)
    }
}

pub(crate) fn list() -> Result<Vec<Listed>, String> {
    let found = found().map_err(|why| why.message())?;
    Ok(found.into_iter().map(|(listed, _)| listed).collect())
}
