#pragma once
#include <google/protobuf/message.h>
#include <google/protobuf/descriptor.h>
#include <google/protobuf/reflection.h>
#include <iostream>

inline void CustomMergeFrom(google::protobuf::Message* dst, const google::protobuf::Message& src) {
    using namespace google::protobuf;

    const Reflection* refl = src.GetReflection();
    const Descriptor* desc = src.GetDescriptor();

    if (dst->GetDescriptor() != desc) {
        // std::cerr << "CustomMergeFrom: Descriptor mismatch!" << std::endl;
        return;
    }

    for (int i = 0; i < desc->field_count(); ++i) {
        const FieldDescriptor* field = desc->field(i);

        // ---------- Handle oneof: only merge if this field is active ----------
        if (field->containing_oneof()) {
            const OneofDescriptor* oneof = field->containing_oneof();
            const FieldDescriptor* active_field = refl->GetOneofFieldDescriptor(src, oneof);
            if (active_field != field) continue;  // not active in source, skip
        }

        if (field->is_repeated() && !field->is_map()) {
            // Replace repeated field
            int size = refl->FieldSize(src, field);
            if (size > 0) {
                refl->ClearField(dst, field);
                for (int j = 0; j < size; ++j) {
                    switch (field->cpp_type()) {
                        case FieldDescriptor::CPPTYPE_INT32:
                            refl->AddInt32(dst, field, refl->GetRepeatedInt32(src, field, j)); break;
                        case FieldDescriptor::CPPTYPE_INT64:
                            refl->AddInt64(dst, field, refl->GetRepeatedInt64(src, field, j)); break;
                        case FieldDescriptor::CPPTYPE_UINT32:
                            refl->AddUInt32(dst, field, refl->GetRepeatedUInt32(src, field, j)); break;
                        case FieldDescriptor::CPPTYPE_UINT64:
                            refl->AddUInt64(dst, field, refl->GetRepeatedUInt64(src, field, j)); break;
                        case FieldDescriptor::CPPTYPE_DOUBLE:
                            refl->AddDouble(dst, field, refl->GetRepeatedDouble(src, field, j)); break;
                        case FieldDescriptor::CPPTYPE_FLOAT:
                            refl->AddFloat(dst, field, refl->GetRepeatedFloat(src, field, j)); break;
                        case FieldDescriptor::CPPTYPE_BOOL:
                            refl->AddBool(dst, field, refl->GetRepeatedBool(src, field, j)); break;
                        case FieldDescriptor::CPPTYPE_ENUM:
                            refl->AddEnum(dst, field, refl->GetRepeatedEnum(src, field, j)); break;
                        case FieldDescriptor::CPPTYPE_STRING:
                            refl->AddString(dst, field, refl->GetRepeatedString(src, field, j)); break;
                        case FieldDescriptor::CPPTYPE_MESSAGE: {
                            Message* sub_dst = refl->AddMessage(dst, field);
                            const Message& sub_src = refl->GetRepeatedMessage(src, field, j);
                            CustomMergeFrom(sub_dst, sub_src);
                            break;
                        }
                        default: break;
                    }
                }
            }
        } else if (field->is_map()) {
            // Default map merging behavior (like MergeFrom)
            int size = refl->FieldSize(src, field);
            for (int j = 0; j < size; ++j) {
                const Message& item = refl->GetRepeatedMessage(src, field, j);
                refl->AddMessage(dst, field)->CopyFrom(item);
            }
        } else {
            // Optional/singular fields
            if (!field->containing_oneof() && !refl->HasField(src, field)) continue;

            switch (field->cpp_type()) {
                case FieldDescriptor::CPPTYPE_INT32:
                    refl->SetInt32(dst, field, refl->GetInt32(src, field)); break;
                case FieldDescriptor::CPPTYPE_INT64:
                    refl->SetInt64(dst, field, refl->GetInt64(src, field)); break;
                case FieldDescriptor::CPPTYPE_UINT32:
                    refl->SetUInt32(dst, field, refl->GetUInt32(src, field)); break;
                case FieldDescriptor::CPPTYPE_UINT64:
                    refl->SetUInt64(dst, field, refl->GetUInt64(src, field)); break;
                case FieldDescriptor::CPPTYPE_DOUBLE:
                    refl->SetDouble(dst, field, refl->GetDouble(src, field)); break;
                case FieldDescriptor::CPPTYPE_FLOAT:
                    refl->SetFloat(dst, field, refl->GetFloat(src, field)); break;
                case FieldDescriptor::CPPTYPE_BOOL:
                    refl->SetBool(dst, field, refl->GetBool(src, field)); break;
                case FieldDescriptor::CPPTYPE_ENUM:
                    refl->SetEnum(dst, field, refl->GetEnum(src, field)); break;
                case FieldDescriptor::CPPTYPE_STRING:
                    refl->SetString(dst, field, refl->GetString(src, field)); break;
                case FieldDescriptor::CPPTYPE_MESSAGE: {
                    Message* sub_dst = refl->MutableMessage(dst, field);
                    const Message& sub_src = refl->GetMessage(src, field);
                    CustomMergeFrom(sub_dst, sub_src);
                    break;
                }
                default: break;
            }
        }
    }
}
