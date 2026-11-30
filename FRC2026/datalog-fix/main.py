import argparse
from pathlib import Path
from wpiutil.log import DataLogReader
from wpiutil import DataLogWriter
from typing import Dict, Any


def get_replacement_map() -> Dict[Any, Any]:
    """
    Define the mapping for replacing entries in the topic.
    Modify this function to customize the replacement behavior.
    
    Example: Replace specific string values, numeric values, etc.
    """
    # Example replacement map - modify this based on your needs
    replacement_map = {
        "kQuasistaticForward": "quasistatic-forward",
        "kQuasistaticReverse": "quasistatic-reverse",
        "kDynamicForward": "dynamic-forward",
        "kDynamicReverse": "dynamic-reverse",
        "kNone": "none",
    }
    return replacement_map


def process_datalog(input_path: Path, output_path: Path, target_topic: str):
    """
    Process a datalog file by replacing entries in a specific topic.
    
    Args:
        input_path: Path to the input datalog file
        output_path: Path to the output datalog file
        target_topic: Name of the topic to modify
    """
    print(f"Loading datalog from: {input_path}")
    reader = DataLogReader(str(input_path))
    replacement_map = get_replacement_map()
    
    # Create output writer
    print(f"Creating output datalog: {output_path}")
    writer = DataLogWriter(str(output_path))
    
    # Track entry IDs and metadata
    entry_mapping = {}  # Maps input entry ID to output entry ID
    entry_names = {}    # Maps entry ID to entry name
    entry_types = {}    # Maps entry ID to entry type
    
    modified_count = 0
    total_records = 0
    
    print(f"Processing datalog (target topic: '{target_topic}')...")
    
    # Iterate through all records in the datalog
    for record in reader:
        total_records += 1
        writer.flush()
        
        if record.isStart():
            print('start')
            # Start record - create corresponding entry in output log
            start_data = record.getStartData()
            entry_id = start_data.entry  # Use the entry ID from start_data, not record.getEntry()
            name = start_data.name
            type_str = start_data.type
            metadata = start_data.metadata
            timestamp = record.getTimestamp()
            
            # Track entry metadata
            entry_names[entry_id] = name
            entry_types[entry_id] = type_str
            
            # Create new entry in output log
            out_entry = writer.start(name, type_str, metadata, timestamp)
            entry_mapping[entry_id] = out_entry
            
            if name == target_topic:
                print(f"  Found target topic '{target_topic}' (type: {type_str})")
            
        elif record.isFinish():
            print('finish')
            # Finish record
            entry_id = record.getEntry()
            timestamp = record.getTimestamp()
            if entry_id in entry_mapping:
                writer.finish(entry_mapping[entry_id], timestamp)
                
        elif record.isSetMetadata():
            print('set metadata')
            # Metadata record
            entry_id = record.getEntry()
            metadata_data = record.getSetMetadataData()
            metadata = metadata_data.metadata
            timestamp = record.getTimestamp()
            if entry_id in entry_mapping:
                writer.setMetadata(entry_mapping[entry_id], metadata, timestamp)
                
        elif not record.isControl():
            print('data')
            # Data record
            entry_id = record.getEntry()
            
            if entry_id not in entry_mapping:
                continue
            
            timestamp = record.getTimestamp()
            out_entry_id = entry_mapping[entry_id]
            entry_name = entry_names.get(entry_id, "")
            entry_type = entry_types.get(entry_id, "")
            
            # Check if this is our target topic
            is_target = (entry_name == target_topic)
            
            # Write data based on type
            # Note: DataLogReader provides type-specific methods
            try:
                if entry_type == "double":
                    print('double')
                    value = record.getDouble()
                    if is_target and value in replacement_map:
                        value = replacement_map[value]
                        modified_count += 1
                    writer.appendDouble(out_entry_id, value, timestamp)
                    
                elif entry_type == "int64":
                    print('int64')
                    value = record.getInteger()
                    if is_target and value in replacement_map:
                        value = replacement_map[value]
                        modified_count += 1
                    writer.appendInteger(out_entry_id, value, timestamp)
                    
                elif entry_type == "string" or entry_type == "json":
                    print('string or json')
                    value = record.getString()
                    if is_target and value in replacement_map:
                        value = replacement_map[value]
                        modified_count += 1
                    writer.appendString(out_entry_id, value, timestamp)
                    
                elif entry_type == "boolean":
                    print('boolean')
                    value = record.getBoolean()
                    if is_target and value in replacement_map:
                        value = replacement_map[value]
                        modified_count += 1
                    writer.appendBoolean(out_entry_id, value, timestamp)
                    
                elif entry_type == "double[]":
                    print('double array')
                    value = record.getDoubleArray()
                    # For arrays, you might want different replacement logic
                    writer.appendDoubleArray(out_entry_id, value, timestamp)
                    
                elif entry_type == "int64[]":
                    print('int64 array')
                    value = record.getIntegerArray()
                    writer.appendIntegerArray(out_entry_id, value, timestamp)
                    
                elif entry_type == "boolean[]":
                    print('boolean array')
                    value = record.getBooleanArray()
                    writer.appendBooleanArray(out_entry_id, value, timestamp)
                    
                elif entry_type == "string[]":
                    print('string array')
                    value = record.getStringArray()
                    writer.appendStringArray(out_entry_id, value, timestamp)
                    
                elif entry_type == "float":
                    print('float')
                    value = record.getFloat()
                    if is_target and value in replacement_map:
                        value = replacement_map[value]
                        modified_count += 1
                    writer.appendFloat(out_entry_id, value, timestamp)
                    
                elif entry_type == "float[]":
                    print('float array')
                    value = record.getFloatArray()
                    writer.appendFloatArray(out_entry_id, value, timestamp)
                    
                elif entry_type.startswith("struct:") or entry_type.startswith("proto:"):
                    print('struct or proto')
                    # Raw binary data for structs/protobuf
                    value = record.getRaw()
                    writer.appendRaw(out_entry_id, value, timestamp)
                    
                else:
                    print('unknown type ' + entry_type)
                    # Unknown type, try raw
                    value = record.getRaw()
                    writer.appendRaw(out_entry_id, value, timestamp)
                    
            except Exception as e:
                print(f"  Warning: Error processing record for entry {entry_name}: {e}")

    print('done')
    
    # Flush and close the writer to ensure data is written to disk
    writer.flush()
    del writer  # This closes the file and finalizes the datalog
    
    print("\nProcessing complete:")
    print(f"  Total records: {total_records}")
    print(f"  Modified entries: {modified_count}")
    print(f"  Output written to: {output_path}")


def main():
    parser = argparse.ArgumentParser(
        description="Fix datalog by replacing entries in a specific topic"
    )
    parser.add_argument(
        "input",
        type=Path,
        help="Path to input datalog file (.wpilog)"
    )
    parser.add_argument(
        "output",
        type=Path,
        help="Path to output datalog file (.wpilog)"
    )
    parser.add_argument(
        "--topic",
        type=str,
        required=True,
        help="Name of the topic to modify"
    )
    
    args = parser.parse_args()
    
    # Validate input file exists
    if not args.input.exists():
        print(f"Error: Input file not found: {args.input}")
        return 1
    
    # Warn if output file already exists
    if args.output.exists():
        response = input(f"Output file {args.output} already exists. Overwrite? (y/N): ")
        if response.lower() != 'y':
            print("Aborted.")
            return 0
    
    # Process the datalog
    try:
        process_datalog(args.input, args.output, args.topic)
        print("Success!")
        return 0
    except Exception as e:
        print(f"Error processing datalog: {e}")
        import traceback
        traceback.print_exc()
        return 1


if __name__ == "__main__":
    exit(main())
